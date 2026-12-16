--------------------------------------------------------------------------------
-- Mrp_Rotation Tests Spec
--------------------------------------------------------------------------------

-- This is a unit test suite for the Mrp Rotation component
package Mrp_Rotation_Tests.Implementation is

   -- Test data and state:
   type Instance is new Mrp_Rotation_Tests.Base_Instance with private;
   type Class_Access is access all Instance'Class;

private
   -- Fixture procedures:
   overriding procedure Set_Up_Test (Self : in out Instance);
   overriding procedure Tear_Down_Test (Self : in out Instance);

   -- Run the algorithm through the rotation of the Python reference test, with
   -- expected values from its reference model, to ensure the Ada to C to C++
   -- integration is sound.
   overriding procedure Test (Self : in out Instance);
   -- Ensure a staged configuration the algorithm would reject is refused at
   -- validation.
   overriding procedure Test_Invalid_Parameter (Self : in out Instance);
   -- Ensure a reset applies a pending configuration update, so the rotation
   -- restarts at identity with the new pointing offset.
   overriding procedure Test_Reset_Applies_Pending_Parameters (Self : in out Instance);
   -- Ensure the apply connector applies a pending spin update without restarting
   -- the rotation, so a stopped spin holds its angle and a resumed spin carries on
   -- from it.
   overriding procedure Test_Apply_Keeps_Rotation (Self : in out Instance);
   -- Ensure a spin axis applied in the middle of a rotation is taken in Rp axes,
   -- not in the axes the rotation has turned to.
   overriding procedure Test_Apply_Changes_Spin_Axis (Self : in out Instance);
   -- Ensure the spin is the signed rate about the spin axis by checking that a
   -- reversed axis with a negated rate gives the reference rotation.
   overriding procedure Test_Spin_Axis_And_Rate (Self : in out Instance);
   -- Ensure a zero spin rate with a zero spin axis is accepted and returns the base
   -- reference with only the pointing offset applied.
   overriding procedure Test_Zero_Spin_Rate (Self : in out Instance);

   -- Test data and state:
   type Instance is new Mrp_Rotation_Tests.Base_Instance with record
      null;
   end record;
end Mrp_Rotation_Tests.Implementation;
