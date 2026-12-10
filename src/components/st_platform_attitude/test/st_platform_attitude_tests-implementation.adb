--------------------------------------------------------------------------------
-- St_Platform_Attitude Tests Body
--------------------------------------------------------------------------------

with Ada.Assertions;
with AUnit.Assertions;
with Interfaces; use Interfaces;
with Basic_Assertions; use Basic_Assertions;
with Non_Finite_Staging;
with Packed_F32x3.Assertion; use Packed_F32x3.Assertion;
with Parameter;
with St_Platform_Attitude_Solution;
with St_Platform_Angular_Velocity;
with St_Att;
with St_Platform_Attitude_Parameters;
with Parameter_Enums.Assertion;
use Parameter_Enums.Parameter_Update_Status;
use Parameter_Enums.Assertion;
with Sys_Time;
with Sys_Time.Assertion; use Sys_Time.Assertion;

package body St_Platform_Attitude_Tests.Implementation is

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
      -- Free component heap:
      Self.Tester.Component_Instance.Destroy;
      Self.Tester.Final_Base;
   end Tear_Down_Test;

   -------------------------------------------------------------------------
   -- Tests:
   -------------------------------------------------------------------------

   -- Run algorithm with representative vectors to ensure the Ada->C->C++
   -- integration is sound. Input conventions, as the star tracker reports them:
   --   Platform_Attitude        : unit quaternion [v0, v1, v2, s] (scalar LAST)
   --                              representing q_PN (inertial -> platform frame)
   --   Platform_Angular_Velocity: rate quaternion [v0, v1, v2, s] (scalar LAST),
   --                              rateQuaternion_PN, whose principal rotation
   --                              vector is the platform-frame angular velocity:
   --                              omega_PN_P = 2 * atan2(|v_vec|, s) / |v_vec| * v_vec
   --   Time_Tag                 : uint64 nanoseconds
   overriding procedure Test (Self : in out Instance) is
      T : Component.St_Platform_Attitude.Implementation.Tester.Instance_Access renames Self.Tester;
      Params : St_Platform_Attitude_Parameters.Instance;

      type Test_Vector is record
         Sigma_Pb                  : Packed_F32x3.T;
         Platform_Attitude         : St_Platform_Attitude_Solution.T;
         Platform_Angular_Velocity : St_Platform_Angular_Velocity.T;
         Expected_Time_Tag         : Interfaces.Unsigned_64;
         Expected_Sigma_Bn         : Packed_F32x3.T;
         Expected_Omega_Bn_B       : Packed_F32x3.T;
      end record;

      -- Case 1: Zero mounting MRP, 30-deg rotation about z, small rate about
      -- [0.01, -0.02, 0.03] rad. With a zero mounting MRP sigma_BN = sigma_PN and
      -- omega_BN_B = omega_PN_P.
      --   q_PN (scalar last, as the star tracker reports it) = [0, 0, sin(pi/12), cos(pi/12)]
      --                                                     = [0, 0, 0.25881905, 0.96592583]
      --   sigma_PN = v/(1+s) = [0, 0, 0.25881905/1.96592583]
      --                      = [0, 0, 0.13165250]
      --   |omega| = sqrt(0.0014) ~= 0.03741657
      --   axis = omega / |omega|
      --   rateQuaternion_PN (scalar last) = [axis*sin(|omega|/2), cos(|omega|/2)]
      --                                   ~= [0.00499996, -0.00999992, 0.01499988, 0.99982493]
      --
      -- Case 2: Zero mounting MRP, 60-deg rotation about x, zero rate
      -- (rate quaternion = identity). Expect sigma_BN = sigma_PN, omega_BN_B = 0.
      --   q_PN (scalar last, as the star tracker reports it) = [sin(pi/6), 0, 0, cos(pi/6)]
      --                                                     = [0.5, 0, 0, 0.86602540]
      --   sigma_PN = [0.5/1.86602540, 0, 0] = [0.26794919, 0, 0]
      --
      -- Case 3: 45-deg z-axis mounting attitude, the MRP [0, 0, tan(pi/16)], + 60-deg
      -- x-axis platform attitude + omega_PN_P = [-0.015, 0.008, 0.022] rad. Mirrors the
      -- Python test_rotated_mounting in _tests/test_stPlatformAttitude.py.
      --   q_PN (scalar last) = [0.5, 0, 0, 0.86602540]
      --   rateQuaternion_PN (scalar last) ~= [-0.00750022, 0.00400012, 0.01100032, 0.99990336]
      --   sigma_BN = addMRP(sigma_PN, -sigma_PB)
      --            ~= [0.25661850, 0.10629486, -0.18410810]
      --   omega_BN_B = dcm_PB^T * omega_PN_P
      --            ~= [-0.01626346, -0.00494975, 0.022]
      -- The solution of case I is stamped I seconds before the tick.
      Tick_Time : constant Sys_Time.T := (Seconds => 10, Subseconds => 0);
      function Solution_Time (Case_Number : in Positive) return Sys_Time.T is
         ((Seconds => Tick_Time.Seconds - Unsigned_32 (Case_Number), Subseconds => 0));

      Test_Cases : constant array (1 .. 3) of Test_Vector := [
         (
            Sigma_Pb => [0.0, 0.0, 0.0],
            Platform_Attitude => (
               Time_Tag          => 1_000_000_000,
               Platform_Attitude => [0.0, 0.0, 0.25881905, 0.96592583]),
            Platform_Angular_Velocity => (
               Time_Tag                  => 1_000_000_000,
               Platform_Angular_Velocity => [0.00499996, -0.00999992, 0.01499988, 0.99982493]),
            Expected_Time_Tag      => 1_000_000_000,
            Expected_Sigma_Bn => [0.0, 0.0, 0.13165250],
            Expected_Omega_Bn_B    => [0.01, -0.02, 0.03]
         ),
         (
            Sigma_Pb => [0.0, 0.0, 0.0],
            Platform_Attitude => (
               Time_Tag          => 1_500_000_000,
               Platform_Attitude => [0.5, 0.0, 0.0, 0.86602540]),
            Platform_Angular_Velocity => (
               Time_Tag                  => 1_500_000_000,
               Platform_Angular_Velocity => [0.0, 0.0, 0.0, 1.0]),
            Expected_Time_Tag      => 1_500_000_000,
            Expected_Sigma_Bn => [0.26794919, 0.0, 0.0],
            Expected_Omega_Bn_B    => [0.0, 0.0, 0.0]
         ),
         (
            Sigma_Pb => [0.0, 0.0, 0.19891237],
            Platform_Attitude => (
               Time_Tag          => 2_000_000_000,
               Platform_Attitude => [0.5, 0.0, 0.0, 0.86602540]),
            Platform_Angular_Velocity => (
               Time_Tag                  => 2_000_000_000,
               Platform_Angular_Velocity => [-0.00750022, 0.00400012, 0.01100032, 0.99990336]),
            Expected_Time_Tag      => 2_000_000_000,
            Expected_Sigma_Bn => [0.25661850, 0.10629486, -0.18410810],
            Expected_Omega_Bn_B    => [-0.01626346, -0.00494975, 0.022]
         )
      ];
   begin
      for I in Test_Cases'Range loop
         -- Stage and apply the mounting attitude parameter for this case:
         Parameter_Update_Status_Assert.Eq
           (T.Stage_Parameter (Params.Sigma_Pb (Test_Cases (I).Sigma_Pb)), Success);
         Parameter_Update_Status_Assert.Eq (T.Update_Parameters, Success);
         T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));

         -- Set data dependencies, stamped with the time of the solution, which is
         -- before the tick:
         T.Platform_Attitude := Test_Cases (I).Platform_Attitude;
         T.Platform_Angular_Velocity := Test_Cases (I).Platform_Angular_Velocity;
         T.Data_Dependency_Timestamp_Override := Solution_Time (I);

         -- Send tick to trigger algorithm:
         T.Tick_T_Send ((Time => Tick_Time, Count => 0));

         -- Verify output was produced, stamped with the time of the solution:
         Natural_Assert.Eq (T.Data_Product_T_Recv_Sync_History.Get_Count, I);
         Natural_Assert.Eq (T.Star_Tracker_Body_Attitude_History.Get_Count, I);
         Sys_Time_Assert.Eq (T.Data_Product_T_Recv_Sync_History.Get (I).Header.Time, Solution_Time (I));

         -- Check output matches expected values:
         declare
            Output : constant St_Att.T := T.Star_Tracker_Body_Attitude_History.Get (I);
         begin
            Unsigned_64_Assert.Eq (Output.Time_Tag, Test_Cases (I).Expected_Time_Tag);
            Packed_F32x3_Assert.Eq
              (Output.Sigma_Bn,
               Test_Cases (I).Expected_Sigma_Bn,
               Epsilon => 1.0E-4);
            Packed_F32x3_Assert.Eq
              (Output.Omega_Bn_B,
               Test_Cases (I).Expected_Omega_Bn_B,
               Epsilon => 1.0E-4);
         end;
      end loop;
   end Test;

   -- The mounting attitude is the component's only parameter, and the algorithm requires
   -- it to be finite. Validation is the only guard keeping a rejected value out of the
   -- throwing Set_Config, so exercise it directly.
   overriding procedure Test_Invalid_Parameter (Self : in out Instance) is
      T : Component.St_Platform_Attitude.Implementation.Tester.Instance_Access renames Self.Tester;
      Params : St_Platform_Attitude_Parameters.Instance;

      Zero_Mounting : constant Packed_F32x3.T := [0.0, 0.0, 0.0];
   begin
      -- The zero mounting MRP is accepted:
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Sigma_Pb (Zero_Mounting)), Success);
      Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Success);

      -- A non-finite mounting attitude is rejected at staging. The value is injected as raw
      -- bytes because the compiler will not let a non-finite Short_Float be written as a
      -- literal, and because that is how one would arrive: as bytes from the ground.
      declare
         Par : Parameter.T := Params.Sigma_Pb (Zero_Mounting);
      begin
         -- Overwrite the first of the three big-endian floats with +infinity.
         Par.Buffer (Par.Buffer'First .. Par.Buffer'First + 3) := [16#7F#, 16#80#, 16#00#, 16#00#];
         -- TODO: Temporary workaround. Remove this condition once the Linux unit
         -- tests use a compiler with the fix, see Non_Finite_Staging.
         if Non_Finite_Staging.Is_Rejected then
            Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Par), Validation_Error);
         end if;
      end;

      -- Restoring a finite attitude makes the set acceptable again, so the rejection above
      -- was caused by the perturbed value rather than by sticky staging state:
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Sigma_Pb (Zero_Mounting)), Success);
      Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Success);
      Parameter_Update_Status_Assert.Eq (T.Update_Parameters, Success);
      T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));
   end Test_Invalid_Parameter;

   -- Ensure a data dependency with the wrong identifier is treated as a wiring
   -- defect and fails the tick's assertion.
   overriding procedure Test_Invalid_Data_Dependency (Self : in out Instance) is
      T : Component.St_Platform_Attitude.Implementation.Tester.Instance_Access renames Self.Tester;
   begin
      T.Data_Dependency_Return_Id_Override := 999;
      begin
         T.Tick_T_Send ((Time => T.System_Time, Count => 0));
         AUnit.Assertions.Assert (False, "A dependency with the wrong identifier should have failed an assertion.");
      exception
         when Ada.Assertions.Assertion_Error =>
            null; -- Expected.
      end;
      Natural_Assert.Eq (T.Star_Tracker_Body_Attitude_History.Get_Count, 0);
   end Test_Invalid_Data_Dependency;

end St_Platform_Attitude_Tests.Implementation;
