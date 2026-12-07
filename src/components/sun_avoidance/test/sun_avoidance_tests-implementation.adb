--------------------------------------------------------------------------------
-- Sun_Avoidance Tests Body
--------------------------------------------------------------------------------

with Interfaces; use Interfaces;
with Ada.Assertions;
with AUnit.Assertions;
with Non_Finite_Staging;
with Parameter;
with Att_Ref;
with Att_Ref.Assertion; use Att_Ref.Assertion;
with Packed_F32;
with Packed_F32x3;
with Parameter_Enums.Assertion;
use Parameter_Enums.Parameter_Update_Status;
use Parameter_Enums.Assertion;
with Sun_Avoidance_Parameters;
with Sys_Time.Arithmetic;

package body Sun_Avoidance_Tests.Implementation is

   -------------------------------------------------------------------------
   -- Test configuration:
   -------------------------------------------------------------------------

   -- The body sits at the identity attitude and the reference is rotated 60 degrees
   -- about the body z axis, so the slew is a 60 degree rotation about z: MRP
   -- [0, 0, tan (15 deg)]. The sensitive axis is body x, which sweeps through the
   -- x-y plane from +x toward the 60 degree direction. The slew rate is 1 degree per
   -- second, so the slew takes 60 seconds.
   Sensitive_Axis : constant Packed_F32x3.T := [1.0, 0.0, 0.0];
   Slew_Rate : constant Packed_F32.T := (Value => 0.017453292);
   Body_Attitude : constant Packed_F32x3.T := [0.0, 0.0, 0.0];
   Input_Reference : constant Att_Ref.T := (
      Sigma_Rn => [0.0, 0.0, 0.267949192],
      Omega_Rn_N => [0.001, -0.002, 0.003],
      Domega_Rn_N => [0.0001, 0.0002, 0.0003]
   );
   Zero_Vector : constant Packed_F32x3.T := [0.0, 0.0, 0.0];

   -- Sun directions in the body frame used by the tests. Along +z the Sun sits on the
   -- sweep axis, clear of the arc the sensitive axis sweeps, so the slew goes the short
   -- way. At 30 degrees in the x-y plane the Sun sits inside that arc, so the slew must
   -- go the long way.
   Sun_Clear_Of_Sweep : constant Packed_F32x3.T := [0.0, 0.0, 1.0];
   Sun_Inside_Sweep : constant Packed_F32x3.T := [0.866025404, 0.5, 0.0];

   -- The MRP of a 10 degree rotation about z, tan (2.5 deg).
   Ten_Degrees : constant Short_Float := 0.043660943;

   Epsilon : constant := 1.0E-5;

   -------------------------------------------------------------------------
   -- Helpers:
   -------------------------------------------------------------------------

   -- Stage and apply the test configuration.
   procedure Apply_Test_Parameters (Self : in out Instance) is
      T : Component.Sun_Avoidance.Implementation.Tester.Instance_Access renames Self.Tester;
      Params : Sun_Avoidance_Parameters.Instance;
   begin
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Sensitive_Hat_B (Sensitive_Axis)), Success);
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Slew_Rate (Slew_Rate)), Success);
      Parameter_Update_Status_Assert.Eq (T.Update_Parameters, Success);
      T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));
   end Apply_Test_Parameters;

   -- Set the inputs and tick at the given number of seconds after the test start time,
   -- returning the reference the tick produces. The tester stamps the data dependencies
   -- with the same time, so they are never stale.
   function Tick_At (Self : in out Instance; Seconds_After_Start : in Natural; Sun_Direction : in Packed_F32x3.T) return Att_Ref.T is
      T : Component.Sun_Avoidance.Implementation.Tester.Instance_Access renames Self.Tester;
   begin
      T.System_Time := (Seconds => 10_000 + Unsigned_32 (Seconds_After_Start), Subseconds => 0);
      T.Spacecraft_Attitude := (Time_Tag => 0.0, Sigma_Bn => Body_Attitude, Omega_Bn_B => [0.0, 0.0, 0.0], R_Hat_Sb_B => [0.0, 0.0, 0.0]);
      T.Sun_Direction := Sun_Direction;
      return T.Att_Ref_Tick_T_Request ((
         Current_Tick => (Time => T.System_Time, Count => 0),
         Call_Time => Sys_Time.Arithmetic.To_Nanoseconds (T.System_Time),
         Reference => Input_Reference));
   end Tick_At;

   -------------------------------------------------------------------------
   -- Fixtures:
   -------------------------------------------------------------------------

   overriding procedure Set_Up_Test (Self : in out Instance) is
   begin
      -- Allocate heap memory to component:
      Self.Tester.Init_Base;

      -- Make necessary connections between tester and component:
      Self.Tester.Connect;

      -- Call component init here.
      Self.Tester.Component_Instance.Init;

      -- Call the component set up method that the assembly would normally call.
      Self.Tester.Component_Instance.Set_Up;
   end Set_Up_Test;

   overriding procedure Tear_Down_Test (Self : in out Instance) is
   begin
      -- Free the C++ algorithm heap:
      Self.Tester.Component_Instance.Destroy;
      -- Free component heap:
      Self.Tester.Final_Base;
   end Tear_Down_Test;

   -------------------------------------------------------------------------
   -- Tests:
   -------------------------------------------------------------------------

   -- Run a slew with the Sun clear of the swept arc to ensure the Ada to C to C++
   -- integration is sound. The returned reference starts at the body attitude and
   -- rotates toward the input reference at the slew rate, with the slew rate added to
   -- the reference rate about the slew axis. Once the slew completes the input
   -- reference passes through unchanged.
   overriding procedure Test (Self : in out Instance) is
   begin
      Apply_Test_Parameters (Self);

      -- At the start the whole 60 degree slew remains, so the reference is the body attitude:
      Att_Ref_Assert.Eq (Tick_At (Self, Seconds_After_Start => 0, Sun_Direction => Sun_Clear_Of_Sweep), (
         Sigma_Rn => [0.0, 0.0, 0.0],
         Omega_Rn_N => [0.001, -0.002, 0.003 + Slew_Rate.Value],
         Domega_Rn_N => Input_Reference.Domega_Rn_N), Epsilon => Epsilon);

      -- Ten seconds in, the reference has turned 10 degrees about +z:
      Att_Ref_Assert.Eq (Tick_At (Self, Seconds_After_Start => 10, Sun_Direction => Sun_Clear_Of_Sweep), (
         Sigma_Rn => [0.0, 0.0, Ten_Degrees],
         Omega_Rn_N => [0.001, -0.002, 0.003 + Slew_Rate.Value],
         Domega_Rn_N => Input_Reference.Domega_Rn_N), Epsilon => Epsilon);

      -- Well after the 60 second slew, the input reference passes through:
      Att_Ref_Assert.Eq (Tick_At (Self, Seconds_After_Start => 100, Sun_Direction => Sun_Clear_Of_Sweep), Input_Reference, Epsilon => Epsilon);
   end Test;

   -- Check that a Sun inside the swept arc makes the slew go the long way around. The
   -- short slew about +z would carry the sensitive axis across the Sun, so the slew
   -- runs about -z instead and the reference turns the other way.
   overriding procedure Test_Long_Way_Around (Self : in out Instance) is
   begin
      Apply_Test_Parameters (Self);

      Att_Ref_Assert.Eq (Tick_At (Self, Seconds_After_Start => 0, Sun_Direction => Sun_Inside_Sweep), (
         Sigma_Rn => [0.0, 0.0, 0.0],
         Omega_Rn_N => [0.001, -0.002, 0.003 - Slew_Rate.Value],
         Domega_Rn_N => Input_Reference.Domega_Rn_N), Epsilon => Epsilon);

      Att_Ref_Assert.Eq (Tick_At (Self, Seconds_After_Start => 10, Sun_Direction => Sun_Inside_Sweep), (
         Sigma_Rn => [0.0, 0.0, -Ten_Degrees],
         Omega_Rn_N => [0.001, -0.002, 0.003 - Slew_Rate.Value],
         Domega_Rn_N => Input_Reference.Domega_Rn_N), Epsilon => Epsilon);
   end Test_Long_Way_Around;

   -- Check that an all-zero Sun position passes the input reference through unchanged,
   -- and that the reset connector is what allows a new slew to be planned.
   overriding procedure Test_Pass_Through_Without_Sun (Self : in out Instance) is
      T : Component.Sun_Avoidance.Implementation.Tester.Instance_Access renames Self.Tester;
   begin
      Apply_Test_Parameters (Self);

      -- With no Sun information, no slew is planned and the reference passes through:
      Att_Ref_Assert.Eq (Tick_At (Self, Seconds_After_Start => 0, Sun_Direction => Zero_Vector), Input_Reference, Epsilon => Epsilon);
      Att_Ref_Assert.Eq (Tick_At (Self, Seconds_After_Start => 10, Sun_Direction => Zero_Vector), Input_Reference, Epsilon => Epsilon);

      -- The slew is planned once, so the Sun appearing later changes nothing:
      Att_Ref_Assert.Eq (Tick_At (Self, Seconds_After_Start => 20, Sun_Direction => Sun_Clear_Of_Sweep), Input_Reference, Epsilon => Epsilon);

      -- After a reset the next tick plans a slew from the current geometry, so the
      -- reference starts over from the body attitude:
      T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));
      Att_Ref_Assert.Eq (Tick_At (Self, Seconds_After_Start => 30, Sun_Direction => Sun_Clear_Of_Sweep), (
         Sigma_Rn => [0.0, 0.0, 0.0],
         Omega_Rn_N => [0.001, -0.002, 0.003 + Slew_Rate.Value],
         Domega_Rn_N => Input_Reference.Domega_Rn_N), Epsilon => Epsilon);
   end Test_Pass_Through_Without_Sun;

   -- The algorithm requires a unit sensitive axis and a positive slew rate. Validation
   -- is the only guard keeping a rejected value out of the throwing Set_Config, so
   -- exercise it directly.
   overriding procedure Test_Invalid_Parameter (Self : in out Instance) is
      T : Component.Sun_Avoidance.Implementation.Tester.Instance_Access renames Self.Tester;
      Params : Sun_Avoidance_Parameters.Instance;

      -- Stage a known-good set, so each rejection below is caused by the single
      -- perturbed value rather than by leftover staging state.
      procedure Stage_Valid_Configuration is
      begin
         Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Sensitive_Hat_B (Sensitive_Axis)), Success);
         Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Slew_Rate (Slew_Rate)), Success);
      end Stage_Valid_Configuration;
   begin
      -- The reference configuration is accepted:
      Stage_Valid_Configuration;
      Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Success);

      -- A sensitive axis that is not a unit vector is rejected:
      Stage_Valid_Configuration;
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Sensitive_Hat_B ([2.0, 0.0, 0.0])), Success);
      Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Validation_Error);

      Stage_Valid_Configuration;
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Sensitive_Hat_B ([0.0, 0.0, 0.0])), Success);
      Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Validation_Error);

      -- A slew rate of zero is rejected:
      Stage_Valid_Configuration;
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Slew_Rate ((Value => 0.0))), Success);
      Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Validation_Error);

      -- A negative slew rate is rejected:
      Stage_Valid_Configuration;
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Slew_Rate ((Value => -0.01))), Success);
      Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Validation_Error);

      -- A non-finite sensitive axis is rejected at staging. The value is injected as raw
      -- bytes because the compiler will not let a non-finite Short_Float be written as a
      -- literal, and because that is how one would arrive: as bytes from the ground.
      Stage_Valid_Configuration;
      declare
         Par : Parameter.T := Params.Sensitive_Hat_B (Sensitive_Axis);
      begin
         -- Overwrite the first of the three big-endian floats with +infinity.
         Par.Buffer (Par.Buffer'First .. Par.Buffer'First + 3) := [16#7F#, 16#80#, 16#00#, 16#00#];
         -- TODO: Temporary workaround. Remove this condition once the Linux unit
         -- tests use a compiler with the fix, see Non_Finite_Staging.
         if Non_Finite_Staging.Is_Rejected then
            Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Par), Validation_Error);
         end if;
      end;

      -- Restoring the reference configuration makes the set acceptable again, so the
      -- rejections above were caused by the perturbed values:
      Stage_Valid_Configuration;
      Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Success);
      Parameter_Update_Status_Assert.Eq (T.Update_Parameters, Success);
      T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));
   end Test_Invalid_Parameter;

   -- A data dependency that comes back with the wrong identifier means the assembly
   -- is wired incorrectly. The component asserts rather than returning a reference.
   overriding procedure Test_Invalid_Data_Dependency (Self : in out Instance) is
      T : Component.Sun_Avoidance.Implementation.Tester.Instance_Access renames Self.Tester;
   begin
      T.Data_Dependency_Return_Id_Override := 999;
      begin
         declare
            Returned : constant Att_Ref.T := Tick_At (Self, Seconds_After_Start => 0, Sun_Direction => Sun_Clear_Of_Sweep);
            pragma Unreferenced (Returned);
         begin
            AUnit.Assertions.Assert (False, "A dependency with the wrong identifier should have failed an assertion.");
         end;
      exception
         when Ada.Assertions.Assertion_Error =>
            null; -- Expected.
      end;
   end Test_Invalid_Data_Dependency;

end Sun_Avoidance_Tests.Implementation;
