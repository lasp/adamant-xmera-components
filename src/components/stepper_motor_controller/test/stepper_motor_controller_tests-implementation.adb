--------------------------------------------------------------------------------
-- Stepper_Motor_Controller Tests Body
--------------------------------------------------------------------------------

with Basic_Assertions; use Basic_Assertions;
with AUnit.Assertions; use AUnit.Assertions;
with Stepper_Controller_Step.Assertion; use Stepper_Controller_Step.Assertion;
with Step_Command_Saturated_Event.Assertion; use Step_Command_Saturated_Event.Assertion;
with Stepper_Motor_Controller_Parameters;
with Stepper_Enums;
with Parameter;
with Parameter_Enums.Assertion;
with Interfaces; use Interfaces;
with Ada.Assertions;
with Ada.Real_Time;
with Data_Product_Enums;
use Parameter_Enums.Parameter_Update_Status;
use Parameter_Enums.Assertion;

package body Stepper_Motor_Controller_Tests.Implementation is

   -- Handy rename for the tester access type:
   subtype Tester_Access is Component.Stepper_Motor_Controller.Implementation.Tester.Instance_Access;

   -- One degree in radians and the full circle as named numbers, so the exact
   -- universal-real values convert to Short_Float once at each use site,
   -- matching the single-precision arithmetic inside the C++ algorithm:
   Deg : constant := 0.01745_32925_19943_29577;
   Two_Pi : constant := 6.28318_53071_79586_48;

   -------------------------------------------------------------------------
   -- Helpers:
   -------------------------------------------------------------------------

   -- Stage the full parameter set and apply it to the algorithm:
   procedure Stage_Config
      (T : in Tester_Access;
       Steps_Per_Revolution : in Unsigned_32;
       Motor_Min_Angle : in Short_Float;
       Motor_Max_Angle : in Short_Float;
       Settle_Count_Max : in Unsigned_32;
       Min_Step_Command : in Unsigned_32;
       Reference_Angle : in Short_Float)
   is
      Params : Stepper_Motor_Controller_Parameters.Instance;
   begin
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Steps_Per_Revolution ((Value => Steps_Per_Revolution))), Success);
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Motor_Min_Angle ((Value => Motor_Min_Angle))), Success);
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Motor_Max_Angle ((Value => Motor_Max_Angle))), Success);
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Settle_Count_Max ((Value => Settle_Count_Max))), Success);
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Min_Step_Command ((Value => Min_Step_Command))), Success);
      Parameter_Update_Status_Assert.Eq (T.Update_Parameters, Success);
      T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));
      -- The reference angle is a data dependency served by the tester:
      T.Reference_Angle := (Value => Reference_Angle);
   end Stage_Config;

   -- Serve a new reference angle from the simulated upstream algorithm:
   procedure Set_Reference
      (T : in Tester_Access;
       Reference_Angle : in Short_Float)
   is
   begin
      T.Reference_Angle := (Value => Reference_Angle);
   end Set_Reference;

   -- Send a tick to run one cycle of the controller:
   procedure Send_Tick (T : in Tester_Access) is
   begin
      T.Tick_T_Send ((Time => T.System_Time, Count => 0));
   end Send_Tick;

   -- Re-initialize the component with a fresh algorithm instance so a new
   -- scenario starts from the reset controller state:
   procedure Restart_Component (T : in Tester_Access) is
   begin
      T.Component_Instance.Destroy;
      T.Component_Instance.Init;
      T.Component_Instance.Set_Up;
   end Restart_Component;

   -------------------------------------------------------------------------
   -- Fixtures:
   -------------------------------------------------------------------------

   overriding procedure Set_Up_Test (Self : in out Instance) is
   begin
      -- Allocate heap memory to component:
      Self.Tester.Init_Base;

      -- Make necessary connections between tester and component:
      Self.Tester.Connect;

      -- Call component init here. The parameter defaults form a valid configuration,
      -- so Init constructs the algorithm with them safely; each test then stages its
      -- own configuration through the parameter interface.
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

   -- Verify nominal move commands with shortest-path wrapping through the full Ada
   -- to C++ path.
   overriding procedure Test_Nominal_Move (Self : in out Instance) is
      T : Tester_Access renames Self.Tester;
   begin
      -- Case 1: forward move. Motor at step 0, reference at 10 degrees with
      -- 360 steps per revolution (1 degree per step) commands 10 steps counter-clockwise.
      Stage_Config (T,
         Steps_Per_Revolution => 360,
         Motor_Min_Angle => 0.0,
         Motor_Max_Angle => Two_Pi,
         Settle_Count_Max => 10,
         Min_Step_Command => 1,
         Reference_Angle => 10.0 * Deg);
      T.Motor_State := (Current_Position => 0, Is_Moving => Stepper_Enums.Motion_Status.Stationary);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 1);
      Stepper_Controller_Step_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get (1),
         (Command => Stepper_Enums.Command_Type.Step_Ccw, Num_Steps => 10));

      -- Case 2: shortest path goes backward across zero. Motor at step 1,
      -- reference at 359 degrees is 2 steps clockwise, not 358 steps
      -- counter-clockwise.
      Restart_Component (T);
      Stage_Config (T,
         Steps_Per_Revolution => 360,
         Motor_Min_Angle => 0.0,
         Motor_Max_Angle => Two_Pi,
         Settle_Count_Max => 10,
         Min_Step_Command => 1,
         Reference_Angle => 359.0 * Deg);
      T.Motor_State := (Current_Position => 1, Is_Moving => Stepper_Enums.Motion_Status.Stationary);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 2);
      Stepper_Controller_Step_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get (2),
         (Command => Stepper_Enums.Command_Type.Step_Cw, Num_Steps => 2));

      -- Case 3: shortest path goes forward across the half-circle seam, and a
      -- full-circle range accepts a reference outside [0, 2*pi]. Motor at step
      -- 170, reference at -170 degrees wraps to 20 steps counter-clockwise.
      Restart_Component (T);
      Stage_Config (T,
         Steps_Per_Revolution => 360,
         Motor_Min_Angle => 0.0,
         Motor_Max_Angle => Two_Pi,
         Settle_Count_Max => 10,
         Min_Step_Command => 1,
         Reference_Angle => -170.0 * Deg);
      T.Motor_State := (Current_Position => 170, Is_Moving => Stepper_Enums.Motion_Status.Stationary);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 3);
      Stepper_Controller_Step_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get (3),
         (Command => Stepper_Enums.Command_Type.Step_Ccw, Num_Steps => 20));

      -- No saturation events were produced by any nominal move:
      Natural_Assert.Eq (T.Event_T_Recv_Sync_History.Get_Count, 0);
   end Test_Nominal_Move;

   -- Verify no step command is issued while the step delta is below the minimum step
   -- command threshold.
   overriding procedure Test_Below_Min_Step_Command (Self : in out Instance) is
      T : Tester_Access renames Self.Tester;
   begin
      -- A 3 step delta is below the minimum step command of 5, so the
      -- controller stays quiescent:
      Stage_Config (T,
         Steps_Per_Revolution => 360,
         Motor_Min_Angle => 0.0,
         Motor_Max_Angle => Two_Pi,
         Settle_Count_Max => 10,
         Min_Step_Command => 5,
         Reference_Angle => 3.0 * Deg);
      T.Motor_State := (Current_Position => 0, Is_Moving => Stepper_Enums.Motion_Status.Stationary);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 0);

      -- A 5 step delta meets the threshold exactly and commands a move:
      Set_Reference (T, 5.0 * Deg);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 1);
      Stepper_Controller_Step_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get (1),
         (Command => Stepper_Enums.Command_Type.Step_Ccw, Num_Steps => 5));
   end Test_Below_Min_Step_Command;

   -- Verify a reference change mid-move produces a halt command and the controller
   -- re-plans from the settled position after the settle duration.
   overriding procedure Test_Interrupt_And_Replan (Self : in out Instance) is
      T : Tester_Access renames Self.Tester;
   begin
      -- Move toward a 20 degree reference from step 0:
      Stage_Config (T,
         Steps_Per_Revolution => 360,
         Motor_Min_Angle => 0.0,
         Motor_Max_Angle => Two_Pi,
         Settle_Count_Max => 2,
         Min_Step_Command => 1,
         Reference_Angle => 20.0 * Deg);
      T.Motor_State := (Current_Position => 0, Is_Moving => Stepper_Enums.Motion_Status.Stationary);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 1);
      Stepper_Controller_Step_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get (1),
         (Command => Stepper_Enums.Command_Type.Step_Ccw, Num_Steps => 20));

      -- Motor under way; the unchanged reference produces no new command:
      T.Motor_State := (Current_Position => 5, Is_Moving => Stepper_Enums.Motion_Status.Moving);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 1);

      -- Retarget to 10 degrees mid-move: the controller halts the motor:
      Set_Reference (T, 10.0 * Deg);
      T.Motor_State := (Current_Position => 8, Is_Moving => Stepper_Enums.Motion_Status.Moving);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 2);
      Stepper_Controller_Step_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get (2),
         (Command => Stepper_Enums.Command_Type.Halt, Num_Steps => 0));

      -- The motor cannot stop mid-step; it keeps moving one more cycle:
      T.Motor_State := (Current_Position => 20, Is_Moving => Stepper_Enums.Motion_Status.Moving);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 2);

      -- Motor reports stationary: the controller enters settling. With a
      -- settle count of 2 (and no enable hold) the controller stays quiescent
      -- for the settling entry cycle plus three counting cycles:
      T.Motor_State := (Current_Position => 20, Is_Moving => Stepper_Enums.Motion_Status.Stationary);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 2);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 2);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 2);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 2);

      -- Back at idle, the controller re-plans from the settled position: the
      -- motor overshot to step 20, so reaching the 10 degree reference takes
      -- 10 steps clockwise:
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 3);
      Stepper_Controller_Step_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get (3),
         (Command => Stepper_Enums.Command_Type.Step_Cw, Num_Steps => 10));

      -- No saturation events during the whole exchange:
      Natural_Assert.Eq (T.Event_T_Recv_Sync_History.Get_Count, 0);
   end Test_Interrupt_And_Replan;

   -- Verify no command is issued from idle while the motor reports motion and the
   -- controller plans the next move from the position where the motor stopped.
   overriding procedure Test_Motor_Moving_At_Idle (Self : in out Instance) is
      T : Tester_Access renames Self.Tester;
   begin
      -- The controller is idle and the motor already moves. The 10 degree
      -- reference differs from the motor position, but the controller sends no
      -- step command to a moving motor; it goes to moving instead:
      Stage_Config (T,
         Steps_Per_Revolution => 360,
         Motor_Min_Angle => 0.0,
         Motor_Max_Angle => Two_Pi,
         Settle_Count_Max => 0,
         Min_Step_Command => 1,
         Reference_Angle => 10.0 * Deg);
      T.Motor_State := (Current_Position => 5, Is_Moving => Stepper_Enums.Motion_Status.Moving);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 0);

      -- Moving: the reference differs from the last commanded target (step 0),
      -- so the controller halts the motor:
      T.Motor_State := (Current_Position => 4, Is_Moving => Stepper_Enums.Motion_Status.Moving);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 1);
      Stepper_Controller_Step_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get (1),
         (Command => Stepper_Enums.Command_Type.Halt, Num_Steps => 0));

      -- Motor reports stationary: the controller enters settling, then with a
      -- settle count of 0 returns to idle on the next cycle:
      T.Motor_State := (Current_Position => 3, Is_Moving => Stepper_Enums.Motion_Status.Stationary);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 1);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 1);

      -- Back at idle with the motor at rest, the controller plans the move from
      -- the position where the motor stopped: 7 steps counter-clockwise from
      -- step 3 to the 10 degree reference:
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 2);
      Stepper_Controller_Step_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get (2),
         (Command => Stepper_Enums.Command_Type.Step_Ccw, Num_Steps => 7));

      -- No saturation events during the whole exchange:
      Natural_Assert.Eq (T.Event_T_Recv_Sync_History.Get_Count, 0);
   end Test_Motor_Moving_At_Idle;

   -- Verify the controller returns from settling to moving when the motor status
   -- shows a commanded move one cycle late.
   overriding procedure Test_Late_Motor_Status (Self : in out Instance) is
      T : Tester_Access renames Self.Tester;
   begin
      -- Move toward a 10 degree reference from step 0:
      Stage_Config (T,
         Steps_Per_Revolution => 360,
         Motor_Min_Angle => 0.0,
         Motor_Max_Angle => Two_Pi,
         Settle_Count_Max => 2,
         Min_Step_Command => 1,
         Reference_Angle => 10.0 * Deg);
      T.Motor_State := (Current_Position => 0, Is_Moving => Stepper_Enums.Motion_Status.Stationary);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 1);
      Stepper_Controller_Step_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get (1),
         (Command => Stepper_Enums.Command_Type.Step_Ccw, Num_Steps => 10));

      -- The motor status does not show the move yet, so the controller enters
      -- settling:
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 1);

      -- The status now shows the move: the controller returns to moving and
      -- sends no command:
      T.Motor_State := (Current_Position => 1, Is_Moving => Stepper_Enums.Motion_Status.Moving);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 1);

      -- Retarget to 20 degrees mid-move. The halt command shows that the
      -- controller is in moving, not in settling or idle:
      Set_Reference (T, 20.0 * Deg);
      T.Motor_State := (Current_Position => 2, Is_Moving => Stepper_Enums.Motion_Status.Moving);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 2);
      Stepper_Controller_Step_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get (2),
         (Command => Stepper_Enums.Command_Type.Halt, Num_Steps => 0));

      -- Motor reports stationary: the settle count starts again from zero. The
      -- controller stays quiescent for the settling entry cycle plus three
      -- counting cycles:
      T.Motor_State := (Current_Position => 3, Is_Moving => Stepper_Enums.Motion_Status.Stationary);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 2);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 2);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 2);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 2);

      -- Back at idle, the controller re-plans from step 3: 17 steps
      -- counter-clockwise to the 20 degree reference:
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 3);
      Stepper_Controller_Step_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get (3),
         (Command => Stepper_Enums.Command_Type.Step_Ccw, Num_Steps => 17));
   end Test_Late_Motor_Status;

   -- Verify references outside a partial motor angle range produce no motion and an
   -- in-range reference uses the linear path.
   overriding procedure Test_Out_Of_Range_Reference (Self : in out Instance) is
      T : Tester_Access renames Self.Tester;
   begin
      -- Partial range of [45, 90] degrees with the motor parked at 60 degrees.
      -- A reference above the range is ignored:
      Stage_Config (T,
         Steps_Per_Revolution => 360,
         Motor_Min_Angle => 45.0 * Deg,
         Motor_Max_Angle => 90.0 * Deg,
         Settle_Count_Max => 10,
         Min_Step_Command => 1,
         Reference_Angle => 200.0 * Deg);
      T.Motor_State := (Current_Position => 60, Is_Moving => Stepper_Enums.Motion_Status.Stationary);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 0);

      -- A reference below the range is also ignored:
      Set_Reference (T, -10.0 * Deg);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 0);

      -- An in-range reference at 50 degrees moves linearly from 60 to 50, 10
      -- steps clockwise (a partial range never wraps):
      Set_Reference (T, 50.0 * Deg);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 1);
      Stepper_Controller_Step_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get (1),
         (Command => Stepper_Enums.Command_Type.Step_Cw, Num_Steps => 10));
   end Test_Out_Of_Range_Reference;

   -- Verify step deltas exceeding the Num_Steps field range are saturated and
   -- reported via event.
   overriding procedure Test_Step_Command_Saturation (Self : in out Instance) is
      T : Tester_Access renames Self.Tester;
   begin
      -- A partial range keeps the delta linear, so a far-away current position
      -- produces a step delta beyond the Num_Steps field range. From step
      -- -100000 to the 60 degree reference is +100060 steps: the command
      -- saturates at 65535 counter-clockwise and the raw delta is reported:
      Stage_Config (T,
         Steps_Per_Revolution => 360,
         Motor_Min_Angle => 45.0 * Deg,
         Motor_Max_Angle => 90.0 * Deg,
         Settle_Count_Max => 10,
         Min_Step_Command => 1,
         Reference_Angle => 60.0 * Deg);
      T.Motor_State := (Current_Position => -100_000, Is_Moving => Stepper_Enums.Motion_Status.Stationary);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 1);
      Stepper_Controller_Step_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get (1),
         (Command => Stepper_Enums.Command_Type.Step_Ccw, Num_Steps => 65_535));
      Natural_Assert.Eq (T.Event_T_Recv_Sync_History.Get_Count, 1);
      Natural_Assert.Eq (T.Step_Command_Saturated_History.Get_Count, 1);
      Step_Command_Saturated_Event_Assert.Eq (T.Step_Command_Saturated_History.Get (1),
         (Commanded_Delta => 100_060,
          Sent_Command => (Command => Stepper_Enums.Command_Type.Step_Ccw, Num_Steps => 65_535)));

      -- The same saturation applies clockwise. From step +100000 to
      -- the 60 degree reference is -99940 steps:
      Restart_Component (T);
      Stage_Config (T,
         Steps_Per_Revolution => 360,
         Motor_Min_Angle => 45.0 * Deg,
         Motor_Max_Angle => 90.0 * Deg,
         Settle_Count_Max => 10,
         Min_Step_Command => 1,
         Reference_Angle => 60.0 * Deg);
      T.Motor_State := (Current_Position => 100_000, Is_Moving => Stepper_Enums.Motion_Status.Stationary);
      Send_Tick (T);
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 2);
      Stepper_Controller_Step_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get (2),
         (Command => Stepper_Enums.Command_Type.Step_Cw, Num_Steps => 65_535));
      Natural_Assert.Eq (T.Event_T_Recv_Sync_History.Get_Count, 2);
      Natural_Assert.Eq (T.Step_Command_Saturated_History.Get_Count, 2);
      Step_Command_Saturated_Event_Assert.Eq (T.Step_Command_Saturated_History.Get (2),
         (Commanded_Delta => -99_940,
          Sent_Command => (Command => Stepper_Enums.Command_Type.Step_Cw, Num_Steps => 65_535)));
   end Test_Step_Command_Saturation;

   -- Verify a stale motor state is accepted and used, while an unavailable motor
   -- state fails an assertion.
   overriding procedure Test_Motor_State_Staleness (Self : in out Instance) is
      T : Tester_Access renames Self.Tester;
   begin
      -- Map a finite stale limit so the served timestamp can age out; the
      -- tester serves the data dependency with id 0 and timestamp (0, 0) by
      -- default:
      T.Component_Instance.Map_Data_Dependencies (
         Motor_State_Id => 0,
         Motor_State_Stale_Limit => Ada.Real_Time.Milliseconds (500),
         Reference_Angle_Id => 1,
         Reference_Angle_Stale_Limit => Ada.Real_Time.Milliseconds (500));

      -- A stale motor state (timestamp far older than the tick's stale
      -- reference) is accepted and the controller still commands the move:
      Stage_Config (T,
         Steps_Per_Revolution => 360,
         Motor_Min_Angle => 0.0,
         Motor_Max_Angle => Two_Pi,
         Settle_Count_Max => 10,
         Min_Step_Command => 1,
         Reference_Angle => 10.0 * Deg);
      T.Motor_State := (Current_Position => 0, Is_Moving => Stepper_Enums.Motion_Status.Stationary);
      T.Tick_T_Send ((Time => (100, 0), Count => 0));
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 1);
      Stepper_Controller_Step_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get (1),
         (Command => Stepper_Enums.Command_Type.Step_Ccw, Num_Steps => 10));

      -- An unavailable motor state indicates a wiring defect and fails the
      -- tick's assertion; no command is produced:
      T.Data_Dependency_Return_Status_Override := Data_Product_Enums.Fetch_Status.Not_Available;
      begin
         Send_Tick (T);
         Assert (False, "An unavailable motor state should have failed an assertion.");
      exception
         when Ada.Assertions.Assertion_Error =>
            null; -- Expected.
      end;
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 1);
   end Test_Motor_State_Staleness;

   -- Verify malformed parameter staging requests are rejected by status.
   overriding procedure Test_Parameter_Staging_Errors (Self : in out Instance) is
      T : Tester_Access renames Self.Tester;
      Params : Stepper_Motor_Controller_Parameters.Instance;
      Param : Parameter.T;
   begin
      -- A parameter with a corrupted (zero) buffer length is rejected:
      Param := Params.Steps_Per_Revolution ((Value => 200));
      Param.Header.Buffer_Length := 0;
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Param), Length_Error);

      -- A parameter with an unknown ID is rejected:
      Param := Params.Steps_Per_Revolution ((Value => 200));
      Param.Header.Id := 1_001;
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Param), Id_Error);

      -- A well-formed parameter still stages successfully afterward:
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Steps_Per_Revolution ((Value => 200))), Success);
      Parameter_Update_Status_Assert.Eq (T.Update_Parameters, Success);
      T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));
   end Test_Parameter_Staging_Errors;

   -- A staged parameter set that the C++ StepperMotorControllerConfig would reject must
   -- be refused by Validate_Parameters, so it never reaches the throwing Set_Config
   -- across the FFI boundary. Each field is perturbed on its own from a valid baseline
   -- and then restored, proving the rejection is attributable to that field. The values
   -- here pass the staging type/range checks and are caught only by the algorithm's
   -- validators. Settle_Count_Max has no invalid case: every tick count is accepted.
   overriding procedure Test_Invalid_Parameter (Self : in out Instance) is
      T : Tester_Access renames Self.Tester;
      Params : Stepper_Motor_Controller_Parameters.Instance;

      -- Stage the full valid set. Every case below starts from this baseline so a
      -- rejection can only come from the single field that was perturbed.
      procedure Stage_Valid_Set is
      begin
         Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Steps_Per_Revolution ((Value => 360))), Success);
         Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Motor_Min_Angle ((Value => 0.0))), Success);
         Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Motor_Max_Angle ((Value => Two_Pi))), Success);
         Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Settle_Count_Max ((Value => 10))), Success);
         Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Min_Step_Command ((Value => 1))), Success);
      end Stage_Valid_Set;
   begin
      -- The baseline set is accepted:
      Stage_Valid_Set;
      Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Success);

      -- Zero steps per revolution is rejected (must be in [1, 100000]):
      Stage_Valid_Set;
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Steps_Per_Revolution ((Value => 0))), Success);
      Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Validation_Error);

      -- More than 100000 steps per revolution is rejected:
      Stage_Valid_Set;
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Steps_Per_Revolution ((Value => 100_001))), Success);
      Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Validation_Error);

      -- A minimum angle equal to the maximum is rejected (must be strictly less):
      Stage_Valid_Set;
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Motor_Min_Angle ((Value => Two_Pi))), Success);
      Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Validation_Error);

      -- A maximum angle outside [-2*pi, 2*pi] is rejected:
      Stage_Valid_Set;
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Motor_Max_Angle ((Value => Two_Pi * 2.0))), Success);
      Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Validation_Error);

      -- A zero minimum step command is rejected (must be greater than zero):
      Stage_Valid_Set;
      Parameter_Update_Status_Assert.Eq (T.Stage_Parameter (Params.Min_Step_Command ((Value => 0))), Success);
      Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Validation_Error);

      -- Restoring validity makes the set acceptable again, so the rejections above
      -- were caused by the perturbed values rather than by sticky staging state:
      Stage_Valid_Set;
      Parameter_Update_Status_Assert.Eq (T.Validate_Parameters, Success);
      Parameter_Update_Status_Assert.Eq (T.Update_Parameters, Success);
      T.Reset_Tick_T_Send ((Time => T.System_Time, Count => 0));
   end Test_Invalid_Parameter;

   -- Ensure a data dependency with the wrong identifier is treated as a wiring
   -- defect and fails the tick's assertion.
   overriding procedure Test_Invalid_Data_Dependency (Self : in out Instance) is
      T : Tester_Access renames Self.Tester;
   begin
      T.Data_Dependency_Return_Id_Override := 999;
      begin
         Send_Tick (T);
         Assert (False, "A dependency with the wrong identifier should have failed an assertion.");
      exception
         when Ada.Assertions.Assertion_Error =>
            null; -- Expected.
      end;
      Natural_Assert.Eq (T.Stepper_Controller_Step_T_Recv_Sync_History.Get_Count, 0);
   end Test_Invalid_Data_Dependency;

end Stepper_Motor_Controller_Tests.Implementation;
