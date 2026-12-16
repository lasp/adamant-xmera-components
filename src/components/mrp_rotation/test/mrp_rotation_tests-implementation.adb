--------------------------------------------------------------------------------
-- Mrp_Rotation Tests Body
--------------------------------------------------------------------------------

with Non_Finite_Staging;
with Parameter;
with Att_Ref.Assertion; use Att_Ref.Assertion;
with Mrp_Rotation_Parameters;
with Packed_F32x3;
with Parameter_Enums.Assertion;
with Sys_Time.Arithmetic;
use Parameter_Enums.Parameter_Update_Status;
use Parameter_Enums.Assertion;

package body Mrp_Rotation_Tests.Implementation is

   -------------------------------------------------------------------------
   -- Test configuration:
   -------------------------------------------------------------------------

   -- Rotation configuration and base reference frame from the Python reference test
   -- (_tests/test_mrpRotation.py).
   Pointing_Offset : constant Packed_F32x3.T := [0.3, 0.5, 0.05];
   -- The pointing offset the reference test reconfigures to:
   New_Pointing_Offset : constant Packed_F32x3.T := [0.34, 0.48, 0.05];
   -- 0.1 degrees per second about the first Rp axis.
   Spin_Axis : constant Packed_F32x3.T := [1.0, 0.0, 0.0];
   Spin_Rate : constant Short_Float := 0.00174532925;
   -- The control period is fixed at initialization, half a second as in the reference test.
   Control_Period : constant Short_Float := 0.5;
   Base_Reference : constant Att_Ref.T := (
      Sigma_Rn => [0.1, 0.2, 0.3],
      Omega_Rn_N => [0.1, 0.0, 0.0],
      Domega_Rn_N => [0.0, 0.0, 0.0]
   );

   -- Expected reference frames, computed independently with the forward Euler MRP
   -- integration and frame composition [RN] = [RRp][RpR0][R0N] of the reference
   -- model. The rotation starts at identity and its axis is fixed in Rp, so the
   -- rates are the same on every tick.
   --
   -- The first four ticks with the configured pointing offset:
   Expected : constant array (1 .. 4) of Att_Ref.T := [
      (Sigma_Rn => [-0.0566287903, -0.9470264789, -0.2846930324],
       Omega_Rn_N => [0.0982663962, 0.0001812234, 0.0000891643],
       Domega_Rn_N => [0.0, -0.0000089164, 0.0000181223]),
      (Sigma_Rn => [-0.0566232661, -0.9471272078, -0.2842727632],
       Omega_Rn_N => [0.0982663962, 0.0001812234, 0.0000891643],
       Domega_Rn_N => [0.0, -0.0000089164, 0.0000181223]),
      (Sigma_Rn => [-0.0566177314, -0.9472277531, -0.2838524612],
       Omega_Rn_N => [0.0982663962, 0.0001812234, 0.0000891643],
       Domega_Rn_N => [0.0, -0.0000089164, 0.0000181223]),
      (Sigma_Rn => [-0.0566121863, -0.9473281148, -0.2834321265],
       Omega_Rn_N => [0.0982663962, 0.0001812234, 0.0000891643],
       Domega_Rn_N => [0.0, -0.0000089164, 0.0000181223])
   ];

   -- The reference model integrates in double precision. The rates are computed from
   -- single precision attitudes, so they agree to about a part in a million.
   Epsilon : constant := 1.0E-6;

   -------------------------------------------------------------------------
   -- Helpers:
   -------------------------------------------------------------------------

   -- Stage and update the rotation configuration. It stays pending until the next
   -- reset applies it. The pointing offset, spin axis, and spin rate are the
   -- reference ones unless a case sets others.
   procedure Apply_Configuration (
      Self : in out Instance;
      Sigma_Rpr0 : in Packed_F32x3.T := Pointing_Offset;
      Spin_Axis_Rp : in Packed_F32x3.T := Spin_Axis;
      Spin_Rate_Rp : in Short_Float := Spin_Rate
   ) is
      T : Component.Mrp_Rotation.Implementation.Tester.Instance_Access renames Self.Tester;
      Params : Mrp_Rotation_Parameters.Instance;
   begin
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Sigma_Rpr0 (Sigma_Rpr0)), Success);
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Spin_Axis_Rp (Spin_Axis_Rp)), Success);
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Spin_Rate ((Value => Spin_Rate_Rp))), Success);
      Parameter_Update_Status_Assert.Eq (T.Update_Parameters, Success);
   end Apply_Configuration;

   -- Request one tick with the base reference frame and check the reference it returns.
   procedure Send_Tick_And_Check (Self : in out Instance; Expected : in Att_Ref.T) is
      T : Component.Mrp_Rotation.Implementation.Tester.Instance_Access renames Self.Tester;
   begin
      -- The references are compared unpacked. The third reference attitude has a
      -- first element whose big-endian bytes are BD 67 E7 FF, and the comparison of
      -- the packed type raises Constraint_Error on that value.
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
      Self.Tester.Component_Instance.Init (Control_Period => Control_Period);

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

   -- Run the algorithm through the rotation of the Python reference test, with
   -- expected values from its reference model, to ensure the Ada to C to C++
   -- integration is sound. Each tick advances the rotation by one control period
   -- before applying it to the base reference, so the attitude changes from tick to
   -- tick while the rates stay constant.
   overriding procedure Test (Self : in out Instance) is
      T : Component.Mrp_Rotation.Implementation.Tester.Instance_Access renames Self.Tester;
   begin
      -- A tick does not apply the updated configuration. The default configuration
      -- has no rotation, so the base reference comes back unchanged:
      Apply_Configuration (Self);
      Send_Tick_And_Check (Self, Base_Reference);

      -- The reset connector applies the configuration and starts the rotation at
      -- identity, so four ticks follow the reference sequence from its start:
      T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));
      for I in Expected'Range loop
         Send_Tick_And_Check (Self, Expected (I));
      end loop;
   end Test;

   -- The algorithm requires a finite pointing offset, spin rate, and spin axis, and a
   -- spin axis of unit length when the spin rate is not zero. Validation is the only
   -- guard keeping a rejected value out of the throwing Set_Config, so exercise it
   -- directly.
   overriding procedure Test_Invalid_Parameter (Self : in out Instance) is
      T : Component.Mrp_Rotation.Implementation.Tester.Instance_Access renames Self.Tester;
      Params : Mrp_Rotation_Parameters.Instance;
      type Axis_List is array (Positive range <>) of Packed_F32x3.T;

      -- Stage a known-good set, so each rejection below is caused by the single
      -- perturbed value rather than by leftover staging state.
      procedure Stage_Valid_Configuration is
      begin
         Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Sigma_Rpr0 (Pointing_Offset)), Success);
         Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Spin_Axis_Rp (Spin_Axis)), Success);
         Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Spin_Rate ((Value => Spin_Rate))), Success);
      end Stage_Valid_Configuration;

      -- Stage a spin axis the algorithm rejects into a known-good set, and check
      -- validation refuses it.
      procedure Expect_Spin_Axis_Rejection (Axis : in Packed_F32x3.T) is
      begin
         Stage_Valid_Configuration;
         Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Spin_Axis_Rp (Axis)), Success);
         Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Validation_Error);
      end Expect_Spin_Axis_Rejection;
   begin
      -- The reference configuration is accepted:
      Stage_Valid_Configuration;
      Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Success);

      -- With a spin rate that is not zero, a spin axis that is zero, or not within
      -- 1e-3 of unit length, is rejected:
      Expect_Spin_Axis_Rejection ([0.0, 0.0, 0.0]);
      Expect_Spin_Axis_Rejection ([0.998, 0.0, 0.0]);
      Expect_Spin_Axis_Rejection ([0.0, 1.002, 0.0]);

      -- With a zero spin rate the spin axis is not used, so the same axes are
      -- accepted:
      for Axis of Axis_List'([[0.0, 0.0, 0.0], [0.998, 0.0, 0.0], [0.0, 1.002, 0.0]]) loop
         Stage_Valid_Configuration;
         Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Spin_Rate ((Value => 0.0))), Success);
         Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Spin_Axis_Rp (Axis)), Success);
         Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Success);
      end loop;

      -- A non-finite spin axis is rejected also with a zero spin rate:
      Stage_Valid_Configuration;
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Spin_Rate ((Value => 0.0))), Success);
      declare
         Par : Parameter.T := Params.Spin_Axis_Rp (Spin_Axis);
      begin
         -- Overwrite the first of the three big-endian floats with +infinity.
         Par.Buffer (Par.Buffer'First .. Par.Buffer'First + 3) := [16#7F#, 16#80#, 16#00#, 16#00#];
         -- TODO: Temporary workaround. Remove this condition once the Linux unit
         -- tests use a compiler with the fix, see Non_Finite_Staging.
         if Non_Finite_Staging.Is_Rejected then
            Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Par), Validation_Error);
         end if;
      end;

      -- A spin axis within the tolerance is accepted; the algorithm normalizes it:
      Stage_Valid_Configuration;
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Spin_Axis_Rp ([1.0005, 0.0, 0.0])), Success);
      Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Success);

      -- A non-finite spin axis is rejected at staging. The value is injected as raw bytes
      -- because the compiler will not let a non-finite Short_Float be written as a literal,
      -- and because that is how one would arrive: as bytes from the ground.
      Stage_Valid_Configuration;
      declare
         Par : Parameter.T := Params.Spin_Axis_Rp (Spin_Axis);
      begin
         -- Overwrite the first of the three big-endian floats with +infinity.
         Par.Buffer (Par.Buffer'First .. Par.Buffer'First + 3) := [16#7F#, 16#80#, 16#00#, 16#00#];
         -- TODO: Temporary workaround. Remove this condition once the Linux unit
         -- tests use a compiler with the fix, see Non_Finite_Staging.
         if Non_Finite_Staging.Is_Rejected then
            Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Par), Validation_Error);
         end if;
      end;

      -- A non-finite pointing offset is rejected the same way:
      Stage_Valid_Configuration;
      declare
         Par : Parameter.T := Params.Sigma_Rpr0 (Pointing_Offset);
      begin
         -- Overwrite the first of the three big-endian floats with +infinity.
         Par.Buffer (Par.Buffer'First .. Par.Buffer'First + 3) := [16#7F#, 16#80#, 16#00#, 16#00#];
         -- TODO: Temporary workaround. Remove this condition once the Linux unit
         -- tests use a compiler with the fix, see Non_Finite_Staging.
         if Non_Finite_Staging.Is_Rejected then
            Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Par), Validation_Error);
         end if;
      end;

      -- A non-finite spin rate is rejected before the algorithm is asked, by the type
      -- validation at staging:
      Stage_Valid_Configuration;
      declare
         Par : Parameter.T := Params.Spin_Rate ((Value => Spin_Rate));
      begin
         -- Overwrite the big-endian float with +infinity.
         Par.Buffer (Par.Buffer'First .. Par.Buffer'First + 3) := [16#7F#, 16#80#, 16#00#, 16#00#];
         Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Par), Validation_Error);
      end;

      -- Restoring the reference configuration makes the set acceptable again, so the
      -- rejections above were caused by the perturbed values:
      Stage_Valid_Configuration;
      Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Success);
      Parameter_Update_Status_Assert.Eq (T.Update_Parameters, Success);
      T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));
   end Test_Invalid_Parameter;

   -- An updated configuration is pending until a state change resets the component.
   -- The reset applies it before restarting the rotation, so the first tick starts
   -- at identity with the new pointing offset rather than continuing the rotation
   -- with the old one.
   overriding procedure Test_Reset_Applies_Pending_Parameters (Self : in out Instance) is
      T : Component.Mrp_Rotation.Implementation.Tester.Instance_Access renames Self.Tester;
      -- The rotation restarted at identity with the new pointing offset:
      Expected_After_Reset : constant array (1 .. 2) of Att_Ref.T := [
         (Sigma_Rn => [-0.1150175946, -0.9468844223, -0.2544873694],
          Omega_Rn_N => [0.0983026237, 0.0003784300, 0.0001479139],
          Domega_Rn_N => [0.0, -0.0000147914, 0.0000378430]),
         (Sigma_Rn => [-0.1150062669, -0.9469478509, -0.2540614390],
          Omega_Rn_N => [0.0983026237, 0.0003784300, 0.0001479139],
          Domega_Rn_N => [0.0, -0.0000147914, 0.0000378430])
      ];
   begin
      -- Advance the rotation by two ticks:
      Apply_Configuration (Self);
      T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));
      for I in 1 .. 2 loop
         Send_Tick_And_Check (Self, Expected (I));
      end loop;

      -- Update the pointing offset. It is pending, so the next tick continues the
      -- rotation with the old one:
      Apply_Configuration (Self, Sigma_Rpr0 => New_Pointing_Offset);
      Send_Tick_And_Check (Self, Expected (3));

      -- The reset applies the new pointing offset and restarts the rotation:
      T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));
      for I in Expected_After_Reset'Range loop
         Send_Tick_And_Check (Self, Expected_After_Reset (I));
      end loop;
   end Test_Reset_Applies_Pending_Parameters;

   -- The apply connector hands a pending spin to the algorithm and leaves the
   -- integrated rotation alone. A zero rate therefore holds the angle the rotation
   -- reached, and the reference rate again carries the rotation on from that angle.
   overriding procedure Test_Apply_Keeps_Rotation (Self : in out Instance) is
      T : Component.Mrp_Rotation.Implementation.Tester.Instance_Access renames Self.Tester;
      -- The rotation held where the third tick left it, with the base rate and
      -- acceleration since nothing spins:
      Expected_Held : constant Att_Ref.T := (
         Sigma_Rn => Expected (3).Sigma_Rn,
         Omega_Rn_N => Base_Reference.Omega_Rn_N,
         Domega_Rn_N => Base_Reference.Domega_Rn_N
      );
   begin
      -- Advance the rotation by two ticks:
      Apply_Configuration (Self);
      T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));
      for I in 1 .. 2 loop
         Send_Tick_And_Check (Self, Expected (I));
      end loop;

      -- Stop the spin. It is pending, so the next tick still spins:
      Apply_Configuration (Self, Spin_Rate_Rp => 0.0);
      Send_Tick_And_Check (Self, Expected (3));

      -- Applied, the rotation holds its angle:
      T.Apply_Parameters_Tick_T_Send ((Time => T.System_Time, Count => 0));
      for I in 1 .. 2 loop
         Send_Tick_And_Check (Self, Expected_Held);
      end loop;

      -- Spinning again, the rotation carries on from the held angle:
      Apply_Configuration (Self);
      T.Apply_Parameters_Tick_T_Send ((Time => T.System_Time, Count => 0));
      Send_Tick_And_Check (Self, Expected (4));
   end Test_Apply_Keeps_Rotation;

   -- A spin axis is in Rp components whenever it is applied. The rotation first
   -- turns about the first Rp axis, far enough that the second axis of R has left
   -- the second axis of Rp, and then about the second Rp axis. A spin about the
   -- turned axis instead would give an attitude several hundredths away.
   overriding procedure Test_Apply_Changes_Spin_Axis (Self : in out Instance) is
      T : Component.Mrp_Rotation.Implementation.Tester.Instance_Access renames Self.Tester;
      -- Half a radian per second, so each tick turns the reference a quarter radian:
      Fast_Rate : constant Short_Float := 0.5;
      Second_Axis : constant Packed_F32x3.T := [0.0, 1.0, 0.0];
      -- Expected reference frames, computed independently with the forward Euler
      -- MRP integration and frame composition of the reference model. Two ticks
      -- about the first Rp axis:
      Expected_First_Axis : constant array (1 .. 2) of Att_Ref.T := [
         (Sigma_Rn => [-0.0546396659, -0.9682997450, -0.1638459678],
          Omega_Rn_N => [-0.3966408961, 0.0519166668, 0.0255436888],
          Domega_Rn_N => [0.0, -0.0025543689, 0.0051916667]),
         (Sigma_Rn => [-0.0518533069, -0.9746620741, -0.0421990802],
          Omega_Rn_N => [-0.3966408961, 0.0519166668, 0.0255436888],
          Domega_Rn_N => [0.0, -0.0025543689, 0.0051916667])
      ];
      -- Then two ticks about the second Rp axis:
      Expected_Second_Axis : constant array (1 .. 2) of Att_Ref.T := [
         (Sigma_Rn => [0.0101397499, -0.8765903219, -0.0434325014],
          Omega_Rn_N => [0.1572829653, 0.4144337085, 0.2737943812],
          Domega_Rn_N => [0.0, -0.0273794381, 0.0414433708]),
         (Sigma_Rn => [0.0613269972, -0.7845986849, -0.0438994541],
          Omega_Rn_N => [0.1571648515, 0.4144337237, 0.2738190432],
          Domega_Rn_N => [0.0, -0.0273819043, 0.0414433724])
      ];
   begin
      -- Turn about the first Rp axis:
      Apply_Configuration (Self, Spin_Rate_Rp => Fast_Rate);
      T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));
      for Reference of Expected_First_Axis loop
         Send_Tick_And_Check (Self, Reference);
      end loop;

      -- Apply the second axis and keep the rotation:
      Apply_Configuration (Self, Spin_Axis_Rp => Second_Axis, Spin_Rate_Rp => Fast_Rate);
      T.Apply_Parameters_Tick_T_Send ((Time => T.System_Time, Count => 0));
      for Reference of Expected_Second_Axis loop
         Send_Tick_And_Check (Self, Reference);
      end loop;
   end Test_Apply_Changes_Spin_Axis;

   -- The spin is the signed rate about the axis, so a reversed axis with a negated
   -- rate gives the reference rotation. A spin axis or rate that is lost or garbled
   -- crossing to the algorithm would not.
   overriding procedure Test_Spin_Axis_And_Rate (Self : in out Instance) is
      T : Component.Mrp_Rotation.Implementation.Tester.Instance_Access renames Self.Tester;
   begin
      Apply_Configuration (Self, Spin_Axis_Rp => [-1.0, 0.0, 0.0], Spin_Rate_Rp => -Spin_Rate);
      T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));
      for I in Expected'Range loop
         Send_Tick_And_Check (Self, Expected (I));
      end loop;
   end Test_Spin_Axis_And_Rate;

   -- With a zero spin rate the spin axis is not used and can be zero. The rotation
   -- stays at identity, so every tick returns the base reference with only the
   -- pointing offset applied, [RN] = [RpR0][R0N], and the base rate and acceleration.
   overriding procedure Test_Zero_Spin_Rate (Self : in out Instance) is
      T : Component.Mrp_Rotation.Implementation.Tester.Instance_Access renames Self.Tester;
      Expected_Offset_Only : constant Att_Ref.T := (
         Sigma_Rn => [-0.0566343042, -0.9469255663, -0.2851132686],
         Omega_Rn_N => Base_Reference.Omega_Rn_N,
         Domega_Rn_N => Base_Reference.Domega_Rn_N
      );
   begin
      Apply_Configuration (Self, Spin_Axis_Rp => [0.0, 0.0, 0.0], Spin_Rate_Rp => 0.0);
      T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));
      for I in 1 .. 3 loop
         Send_Tick_And_Check (Self, Expected_Offset_Only);
      end loop;
   end Test_Zero_Spin_Rate;

end Mrp_Rotation_Tests.Implementation;
