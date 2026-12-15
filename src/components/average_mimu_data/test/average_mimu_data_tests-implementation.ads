--------------------------------------------------------------------------------
-- Average_Mimu_Data Tests Spec
--------------------------------------------------------------------------------

-- This is a unit test suite for the Average Mimu Data component
package Average_Mimu_Data_Tests.Implementation is

   -- Test data and state:
   type Instance is new Average_Mimu_Data_Tests.Base_Instance with private;
   type Class_Access is access all Instance'Class;

private
   -- Fixture procedures:
   overriding procedure Set_Up_Test (Self : in out Instance);
   overriding procedure Tear_Down_Test (Self : in out Instance);

   -- Zero mounting MRP and uniform data - output equals scaled input.
   overriding procedure Test_Zero_Mounting (Self : in out Instance);
   -- A 90-degree Z-rotation mounting attitude transforms the averaged result into
   -- the body frame.
   overriding procedure Test_Rotated_Mounting (Self : in out Instance);
   -- Non-uniform data with negative values averages correctly across signs.
   overriding procedure Test_Mixed_Signs (Self : in out Instance);
   -- Per-sample time windowing excludes samples older than the averaging window.
   overriding procedure Test_Time_Filtering (Self : in out Instance);
   -- A tick with nothing buffered still publishes a zero result.
   overriding procedure Test_Empty_Buffer (Self : in out Instance);
   -- Multiple packets buffered before one tick are all averaged together.
   overriding procedure Test_Multi_Packet (Self : in out Instance);
   -- A packet beyond the buffer capacity triggers the overflow event and is dropped.
   overriding procedure Test_Buffer_Overflow (Self : in out Instance);
   -- Test that an invalid parameter throws the appropriate event and out-of-range
   -- windows are rejected.
   overriding procedure Test_Invalid_Parameter (Self : in out Instance);
   -- Independent gyro and accel averaging windows select different sample sets from
   -- one packet.
   overriding procedure Test_Asymmetric_Windows (Self : in out Instance);
   -- A 0.0 s averaging window keeps only the single newest sample.
   overriding procedure Test_Zero_Window (Self : in out Instance);
   -- Ensure staged parameter values the algorithm would reject are refused at
   -- validation.
   overriding procedure Test_Invalid_Config_Parameter (Self : in out Instance);
   -- The average covers the packets of earlier ticks, each packet is averaged once,
   -- and the buffer takes new packets after a tick.
   overriding procedure Test_Rolling_Average_Across_Ticks (Self : in out Instance);
   -- With two-second windows, a full packet ring overwrites its oldest packets.
   overriding procedure Test_Ring_Eviction (Self : in out Instance);
   -- After a gap in packet times, older packets within the window stay in the average.
   overriding procedure Test_Packet_Time_Gap (Self : in out Instance);
   -- The three-axis mounting attitude of the algorithm's reference test transforms
   -- the average into the body frame.
   overriding procedure Test_Reference_Mounting (Self : in out Instance);
   -- Ensure the reset connector clears the stored packets, so the next packet is
   -- averaged alone.
   overriding procedure Test_Reset (Self : in out Instance);

   -- Test data and state:
   type Instance is new Average_Mimu_Data_Tests.Base_Instance with record
      null;
   end record;
end Average_Mimu_Data_Tests.Implementation;
