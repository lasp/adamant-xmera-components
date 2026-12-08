--------------------------------------------------------------------------------
-- Att_Ref_Correction Tests Spec
--------------------------------------------------------------------------------

-- This is a unit test suite for the Att Ref Correction component
package Att_Ref_Correction_Tests.Implementation is

   -- Test data and state:
   type Instance is new Att_Ref_Correction_Tests.Base_Instance with private;
   type Class_Access is access all Instance'Class;

private
   -- Fixture procedures:
   overriding procedure Set_Up_Test (Self : in out Instance);
   overriding procedure Tear_Down_Test (Self : in out Instance);

   -- Run the algorithm through the direct and transposed rotations of the Python
   -- reference test, with expected values from its reference model, to ensure the
   -- Ada to C to C++ integration is sound.
   overriding procedure Test (Self : in out Instance);
   -- Ensure a staged configuration with a non-finite rotation or an undefined
   -- direction is refused.
   overriding procedure Test_Invalid_Parameter (Self : in out Instance);
   -- Ensure an updated configuration stays pending until a reset applies it.
   overriding procedure Test_Reset_Applies_Pending_Parameters (Self : in out Instance);

   -- Test data and state:
   type Instance is new Att_Ref_Correction_Tests.Base_Instance with record
      null;
   end record;
end Att_Ref_Correction_Tests.Implementation;
