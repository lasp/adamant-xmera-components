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
   Body_Correction : constant Packed_F32x3.T := [0.3, 0.5, 0.0];
   Pointing_Offset : constant Packed_F32x3.T := [0.0, 0.0, 0.05];
   -- The pointing offset the reference test reconfigures to:
   New_Pointing_Offset : constant Packed_F32x3.T := [0.04, -0.02, 0.0];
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
   -- integration and frame composition [RN] = [RRp][RpRc][RcR0][R0N] of the
   -- reference model. The rotation starts at identity and its axis is fixed in the
   -- body, so the rates are the same on every tick.
   --
   -- The first four ticks with the configured pointing offset:
   Expected : constant array (1 .. 4) of Att_Ref.T := [
      (Sigma_Rn => [0.1271924180, 0.9562164045, 0.2327778772],
       Omega_Rn_N => [0.0983122227, 0.0004374178, 0.0000790414],
       Domega_Rn_N => [0.0, -0.0000079041, 0.0000437418]),
      (Sigma_Rn => [0.1272028006, 0.9563709595, 0.2323735235],
       Omega_Rn_N => [0.0983122227, 0.0004374178, 0.0000790414],
       Domega_Rn_N => [0.0, -0.0000079041, 0.0000437418]),
      (Sigma_Rn => [0.1272131602, 0.9565253509, 0.2319690809],
       Omega_Rn_N => [0.0983122227, 0.0004374178, 0.0000790414],
       Domega_Rn_N => [0.0, -0.0000079041, 0.0000437418]),
      (Sigma_Rn => [0.1272234970, 0.9566795788, 0.2315645497],
       Omega_Rn_N => [0.0983122227, 0.0004374178, 0.0000790414],
       Domega_Rn_N => [0.0, -0.0000079041, 0.0000437418])
   ];

   -- The reference model integrates in double precision. The rates are computed from
   -- single precision attitudes, so they agree to about a part in a million.
   Epsilon : constant := 1.0E-6;

   -------------------------------------------------------------------------
   -- Helpers:
   -------------------------------------------------------------------------

   -- Stage and update the rotation configuration. It stays pending until the next
   -- reset applies it. The body correction is the same in every case, and the
   -- pointing offset, spin axis, and spin rate are the reference ones unless a case
   -- sets others.
   procedure Apply_Configuration (
      Self : in out Instance;
      Sigma_Rprc : in Packed_F32x3.T := Pointing_Offset;
      Spin_Axis_Rp : in Packed_F32x3.T := Spin_Axis;
      Spin_Rate_Rp : in Short_Float := Spin_Rate
   ) is
      T : Component.Mrp_Rotation.Implementation.Tester.Instance_Access renames Self.Tester;
      Params : Mrp_Rotation_Parameters.Instance;
   begin
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Sigma_Rcr0 (Body_Correction)), Success);
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Sigma_Rprc (Sigma_Rprc)), Success);
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Spin_Axis_Rp (Spin_Axis_Rp)), Success);
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Spin_Rate ((Value => Spin_Rate_Rp))), Success);
      Parameter_Update_Status_Assert.Eq (T.Update_Parameters, Success);
   end Apply_Configuration;

   -- Request one tick with the base reference frame and check the reference it returns.
   procedure Send_Tick_And_Check (Self : in out Instance; Expected : in Att_Ref.T) is
      T : Component.Mrp_Rotation.Implementation.Tester.Instance_Access renames Self.Tester;
   begin
      Att_Ref_Assert.Eq (
         T.Att_Ref_Tick_T_Request ((
            Current_Tick => (Time => T.System_Time, Count => 0),
            Call_Time => Sys_Time.Arithmetic.To_Nanoseconds (T.System_Time),
            Reference => Base_Reference)),
         Expected, Epsilon => Epsilon);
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

   -- The algorithm requires a finite body correction, pointing offset, and spin rate,
   -- and a finite spin axis of unit length. Validation is the only guard keeping a
   -- rejected value out of the throwing Set_Config, so exercise it directly.
   overriding procedure Test_Invalid_Parameter (Self : in out Instance) is
      T : Component.Mrp_Rotation.Implementation.Tester.Instance_Access renames Self.Tester;
      Params : Mrp_Rotation_Parameters.Instance;

      -- Stage a known-good set, so each rejection below is caused by the single
      -- perturbed value rather than by leftover staging state.
      procedure Stage_Valid_Configuration is
      begin
         Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Sigma_Rcr0 (Body_Correction)), Success);
         Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Sigma_Rprc (Pointing_Offset)), Success);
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

      -- A spin axis that is zero, or not within 1e-3 of unit length, is rejected:
      Expect_Spin_Axis_Rejection ([0.0, 0.0, 0.0]);
      Expect_Spin_Axis_Rejection ([0.998, 0.0, 0.0]);
      Expect_Spin_Axis_Rejection ([0.0, 1.002, 0.0]);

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
         Par : Parameter.T := Params.Sigma_Rprc (Pointing_Offset);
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
         (Sigma_Rn => [0.0403984316, 0.9229082859, 0.1432314057],
          Omega_Rn_N => [0.0982769650, 0.0001841562, -0.0002083537],
          Domega_Rn_N => [0.0, 0.0000208354, 0.0000184156]),
         (Sigma_Rn => [0.0404266498, 0.9229869697, 0.1428312159],
          Omega_Rn_N => [0.0982769650, 0.0001841562, -0.0002083537],
          Domega_Rn_N => [0.0, 0.0000208354, 0.0000184156])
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
      Apply_Configuration (Self, Sigma_Rprc => New_Pointing_Offset);
      Send_Tick_And_Check (Self, Expected (3));

      -- The reset applies the new pointing offset and restarts the rotation:
      T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));
      for I in Expected_After_Reset'Range loop
         Send_Tick_And_Check (Self, Expected_After_Reset (I));
      end loop;
   end Test_Reset_Applies_Pending_Parameters;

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

end Mrp_Rotation_Tests.Implementation;
