--------------------------------------------------------------------------------
-- Att_Ref_Correction Component Tester Spec
--------------------------------------------------------------------------------

-- Includes:
with Component.Att_Ref_Correction_Reciprocal;

-- Attitude reference correction. Applies one fixed rotation to an input attitude
-- reference frame and returns the resulting reference attitude. The output frame
-- is fixed in the input frame, so the reference rate and acceleration pass
-- through unchanged. Wraps the AttRefCorrectionAlgorithm C++ algorithm via its C
-- shim.
package Component.Att_Ref_Correction.Implementation.Tester is

   use Component.Att_Ref_Correction_Reciprocal;
   -- Component class instance:
   type Instance is new Component.Att_Ref_Correction_Reciprocal.Base_Instance with record
      -- The component instance under test:
      Component_Instance : aliased Component.Att_Ref_Correction.Implementation.Instance;
   end record;
   type Instance_Access is access all Instance;

   ---------------------------------------
   -- Test initialization functions:
   ---------------------------------------
   procedure Connect (Self : in out Instance);

   -----------------------------------------------
   -- Special primitives for aiding in the staging,
   -- fetching, and updating of parameters
   -----------------------------------------------
   -- Stage a parameter value within the component
   not overriding function Stage_Parameter (Self : in out Instance; Par : in Parameter.T) return Parameter_Update_Status.E;
   -- Fetch the value of a parameter with the component
   not overriding function Fetch_Parameter (Self : in out Instance; Id : in Parameter_Types.Parameter_Id; Par : out Parameter.T) return Parameter_Update_Status.E;
   -- Ask the component to validate all parameters. This will call the
   -- Validate_Parameters subprogram within the component implementation,
   -- which allows custom checking of the parameter set prior to updating.
   not overriding function Validate_Parameters (Self : in out Instance) return Parameter_Update_Status.E;
   -- Tell the component it is OK to atomically update all of its
   -- working parameter values with the staged values.
   not overriding function Update_Parameters (Self : in out Instance) return Parameter_Update_Status.E;
   -- Tell the component to forget any staged parameter values that
   -- have not yet been marked for update.
   not overriding function Discard_Parameters (Self : in out Instance) return Parameter_Update_Status.E;

end Component.Att_Ref_Correction.Implementation.Tester;
