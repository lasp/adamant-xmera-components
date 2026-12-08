--------------------------------------------------------------------------------
-- Att_Ref_Correction Tests Body
--------------------------------------------------------------------------------

with Non_Finite_Staging;
with Parameter;
with Att_Ref.Assertion; use Att_Ref.Assertion;
with Att_Ref_Correction_Enums; use Att_Ref_Correction_Enums.Correction_Direction;
with Att_Ref_Correction_Parameters;
with Basic_Types;
with Packed_F32x3;
with Parameter_Enums.Assertion;
with Sys_Time.Arithmetic;
use Parameter_Enums.Parameter_Update_Status;
use Parameter_Enums.Assertion;

package body Att_Ref_Correction_Tests.Implementation is

   -------------------------------------------------------------------------
   -- Test configuration:
   -------------------------------------------------------------------------

   -- Fixed rotation and base reference frame from the Python reference test
   -- (_tests/test_attRefCorrection.py).
   Rotation : constant Packed_F32x3.T := [-0.2, 0.1, 0.05];
   -- The rotation the reference test reconfigures to:
   New_Rotation : constant Packed_F32x3.T := [0.3, -0.4, 0.2];
   Base_Reference : constant Att_Ref.T := (
      Sigma_Rn => [0.1, 0.2, 0.3],
      Omega_Rn_N => [0.01, -0.02, 0.03],
      Domega_Rn_N => [0.0001, 0.0002, -0.0003]
   );

   -- Expected reference attitudes, computed independently in double precision with
   -- the frame composition [RN] = [RR0][R0N] of the reference model, where [RR0] is
   -- the DCM of the rotation for Direct and its transpose for Transposed. The output
   -- frame is fixed in the input frame, so the rate and acceleration are the base ones.
   Expected_Direct : constant Att_Ref.T := (
      Sigma_Rn => [-0.1199672584, 0.1488719497, 0.4371514810],
      Omega_Rn_N => Base_Reference.Omega_Rn_N,
      Domega_Rn_N => Base_Reference.Domega_Rn_N
   );
   Expected_Transposed : constant Att_Ref.T := (
      Sigma_Rn => [0.2957054032, 0.2250927845, 0.1361642647],
      Omega_Rn_N => Base_Reference.Omega_Rn_N,
      Domega_Rn_N => Base_Reference.Domega_Rn_N
   );
   -- With the rotation the reference test reconfigures to:
   Expected_New_Direct : constant Att_Ref.T := (
      Sigma_Rn => [0.6359004507, -0.0607485793, 0.1812659220],
      Omega_Rn_N => Base_Reference.Omega_Rn_N,
      Domega_Rn_N => Base_Reference.Domega_Rn_N
   );

   -- The algorithm composes the rotation in single precision.
   Epsilon : constant := 1.0E-6;

   -------------------------------------------------------------------------
   -- Helpers:
   -------------------------------------------------------------------------

   -- Stage and update the configuration. It stays pending until the next reset
   -- applies it.
   procedure Apply_Configuration (
      Self : in out Instance;
      Sigma_Rr0 : in Packed_F32x3.T := Rotation;
      Direction : in Att_Ref_Correction_Enums.Correction_Direction.E := Direct
   ) is
      T : Component.Att_Ref_Correction.Implementation.Tester.Instance_Access renames Self.Tester;
      Params : Att_Ref_Correction_Parameters.Instance;
   begin
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Sigma_Rr0 (Sigma_Rr0)), Success);
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Direction ((Value => Direction))), Success);
      Parameter_Update_Status_Assert.Eq (T.Update_Parameters, Success);
   end Apply_Configuration;

   -- Request one tick with the base reference frame and check the reference it returns.
   procedure Send_Tick_And_Check (Self : in out Instance; Expected : in Att_Ref.T) is
      T : Component.Att_Ref_Correction.Implementation.Tester.Instance_Access renames Self.Tester;
   begin
      Att_Ref_U_Assert.Eq (
         Att_Ref.Unpack (T.Att_Ref_Tick_T_Request ((
            Current_Tick => (Time => T.System_Time, Count => 0),
            Call_Time => Sys_Time.Arithmetic.To_Nanoseconds (T.System_Time),
            Reference => Base_Reference))),
         Att_Ref.Unpack (Expected), Epsilon => Epsilon);
   end Send_Tick_And_Check;

   -------------------------------------------------------------------------
   -- Fixtures:
   -------------------------------------------------------------------------

   overriding procedure Set_Up_Test (Self : in out Instance) is
   begin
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
   end Tear_Down_Test;

   -------------------------------------------------------------------------
   -- Tests:
   -------------------------------------------------------------------------

   -- Run the algorithm through the direct and transposed rotations of the Python
   -- reference test, with expected values from its reference model, to ensure the
   -- Ada to C to C++ integration is sound.
   overriding procedure Test (Self : in out Instance) is
      T : Component.Att_Ref_Correction.Implementation.Tester.Instance_Access renames Self.Tester;
   begin
      -- The default configuration has no rotation, so the base reference comes back
      -- unchanged:
      Send_Tick_And_Check (Self, Base_Reference);

      -- The direct rotation:
      Apply_Configuration (Self, Direction => Direct);
      T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));
      Send_Tick_And_Check (Self, Expected_Direct);

      -- The transposed rotation. A direction that is lost or garbled crossing to the
      -- algorithm would give the direct one:
      Apply_Configuration (Self, Direction => Transposed);
      T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));
      Send_Tick_And_Check (Self, Expected_Transposed);

      -- The algorithm holds no state, so the same reference comes back on every tick:
      Send_Tick_And_Check (Self, Expected_Transposed);
   end Test;

   -- The algorithm requires a finite rotation and a defined direction. Both are
   -- refused by the type validation at staging, before the algorithm is asked. The
   -- values are injected as raw bytes because the compiler will not let them be
   -- written as literals, and because that is how they would arrive: as bytes from
   -- the ground.
   overriding procedure Test_Invalid_Parameter (Self : in out Instance) is
      T : Component.Att_Ref_Correction.Implementation.Tester.Instance_Access renames Self.Tester;
      Params : Att_Ref_Correction_Parameters.Instance;
   begin
      -- The reference configuration is accepted:
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Sigma_Rr0 (Rotation)), Success);
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Direction ((Value => Transposed))), Success);
      Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Success);

      -- A non-finite rotation is rejected:
      declare
         Par : Parameter.T := Params.Sigma_Rr0 (Rotation);
      begin
         -- Overwrite the first of the three big-endian floats with +infinity.
         Par.Buffer (Par.Buffer'First .. Par.Buffer'First + 3) := [16#7F#, 16#80#, 16#00#, 16#00#];
         -- TODO: Temporary workaround. Remove this condition once the Linux unit
         -- tests use a compiler with the fix, see Non_Finite_Staging.
         if Non_Finite_Staging.Is_Rejected then
            Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Par), Validation_Error);
         end if;
      end;

      -- A byte one past the last direction is rejected, and the last direction is
      -- accepted:
      declare
         Par : Parameter.T := Params.Direction ((Value => Direct));
      begin
         Par.Buffer (Par.Buffer'First) := Basic_Types.Byte (Natural (
            Att_Ref_Correction_Enums.Correction_Direction.E'Pos (
               Att_Ref_Correction_Enums.Correction_Direction.E'Last)) + 1);
         Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Par), Validation_Error);
         Par.Buffer (Par.Buffer'First) := Basic_Types.Byte (
            Att_Ref_Correction_Enums.Correction_Direction.E'Pos (
               Att_Ref_Correction_Enums.Correction_Direction.E'Last));
         Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Par), Success);
      end;

      -- The rejected values did not replace the staged ones, so the reference
      -- configuration is still acceptable and applies on the next reset:
      Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Success);
      Parameter_Update_Status_Assert.Eq (T.Update_Parameters, Success);
      T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));
      Send_Tick_And_Check (Self, Expected_Transposed);
   end Test_Invalid_Parameter;

   -- An updated configuration is pending until a state change resets the component,
   -- so a tick before the reset still applies the old rotation.
   overriding procedure Test_Reset_Applies_Pending_Parameters (Self : in out Instance) is
      T : Component.Att_Ref_Correction.Implementation.Tester.Instance_Access renames Self.Tester;
   begin
      Apply_Configuration (Self);
      T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));
      Send_Tick_And_Check (Self, Expected_Direct);

      -- Update the rotation. It is pending, so the next tick applies the old one:
      Apply_Configuration (Self, Sigma_Rr0 => New_Rotation);
      Send_Tick_And_Check (Self, Expected_Direct);

      -- The reset applies the new rotation:
      T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));
      Send_Tick_And_Check (Self, Expected_New_Direct);
   end Test_Reset_Applies_Pending_Parameters;

end Att_Ref_Correction_Tests.Implementation;
