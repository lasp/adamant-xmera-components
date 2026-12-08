--------------------------------------------------------------------------------
-- Att_Ref_Correction Component Implementation Body
--------------------------------------------------------------------------------

with Att_Ref.C;
with Packed_F32x3.C;
with Packed_F32x3_Record.C;

package body Component.Att_Ref_Correction.Implementation is

   --------------------------------------------------
   -- Subprogram for implementation init method:
   --------------------------------------------------
   -- Initializes the attitude reference correction algorithm with the default
   -- parameter values.
   overriding procedure Init (Self : in out Instance) is
      -- The rotation crosses to the algorithm by pointer, so it needs an object to
      -- point at.
      Sigma_Rr0_C : aliased constant Packed_F32x3_Record.C.U_C := (Value => Packed_F32x3.C.To_C (Self.Sigma_Rr0));
   begin
      -- Create throws on an invalid configuration, so the parameter defaults must form a
      -- valid one. The generated Assert_Valid_Parameter_Defaults checks them at startup
      -- and in unit test set up.
      Self.Alg := Create (
         Sigma_Rr0 => Sigma_Rr0_C'Access,
         Direction => Att_Ref_Correction_Enums.Correction_Direction.C.To_C (Self.Direction.Value));
   end Init;

   not overriding procedure Destroy (Self : in out Instance) is
   begin
      -- Free the C++ heap data.
      Destroy (Self.Alg);
   end Destroy;

   ---------------------------------------
   -- Invokee connector primitives:
   ---------------------------------------
   -- Rotate the attitude reference in the argument by the configured fixed rotation
   -- and return the result.
   overriding function Att_Ref_Tick_T_Service (Self : in out Instance; Arg : in Att_Ref_Tick.T) return Att_Ref.T is
      -- The reference crosses to the algorithm by pointer, so it needs an object to
      -- point at.
      Base_Reference_C : aliased constant Att_Ref.C.U_C := Att_Ref.C.Unpack (Arg.Reference);
   begin
      -- Call the C algorithm and hand the corrected reference back to the caller.
      -- Update is qualified because Parameter_Enums also declares one.
      return Att_Ref.C.Pack (Att_Ref_Correction_Algorithm_C.Update (Self.Alg, Att_Ref_Input => Base_Reference_C'Access));
   end Att_Ref_Tick_T_Service;

   -- Apply any pending parameter update. Called on GNC state change.
   overriding procedure Reset_Tick_T_Recv_Sync (Self : in out Instance; Arg : in Tick.T) is
      Ignore : Tick.T renames Arg;
   begin
      Self.Update_Parameters;
   end Reset_Tick_T_Recv_Sync;

   -- The parameter update connector.
   overriding procedure Parameter_Update_T_Modify (Self : in out Instance; Arg : in out Parameter_Update.T) is
   begin
      -- Process the parameter update, staging, validating, updating, discarding, or fetching parameters as requested.
      Self.Process_Parameter_Update (Arg);
   end Parameter_Update_T_Modify;

   -----------------------------------------------
   -- Parameter handlers:
   -----------------------------------------------
   -- Description:
   --    Parameters for the Att Ref Correction component.

   -- This procedure is called when the parameters of a component have been updated. In this case we
   -- push the whole configuration into the C algorithm so subsequent updates apply the new rotation.
   overriding procedure Update_Parameters_Action (Self : in out Instance) is
      Sigma_Rr0_C : aliased constant Packed_F32x3_Record.C.U_C := (Value => Packed_F32x3.C.To_C (Self.Sigma_Rr0));
   begin
      -- The values were checked by Validate_Parameters at staging, so Set_Config will not
      -- reject them.
      Set_Config (
         Self.Alg,
         Sigma_Rr0 => Sigma_Rr0_C'Access,
         Direction => Att_Ref_Correction_Enums.Correction_Direction.C.To_C (Self.Direction.Value));
   end Update_Parameters_Action;

   -- Validate a staged parameter set before it is applied by asking the algorithm's own
   -- non-throwing Validate_Config predicate, so the config rules live solely in the
   -- algorithm. Rejecting an invalid update here at staging keeps it from reaching the
   -- throwing Create/Set_Config across the FFI boundary.
   overriding function Validate_Parameters (
      Self : in out Instance;
      Sigma_Rr0 : in Packed_F32x3.U;
      Direction : in Packed_Correction_Direction.U
   ) return Parameter_Validation_Status.E is
      Ignore : Instance renames Self;
      Sigma_Rr0_C : aliased constant Packed_F32x3_Record.C.U_C := (Value => Packed_F32x3.C.To_C (Sigma_Rr0));
   begin
      if Validate_Config (
            Sigma_Rr0 => Sigma_Rr0_C'Access,
            Direction => Att_Ref_Correction_Enums.Correction_Direction.C.To_C (Direction.Value))
      then
         return Parameter_Validation_Status.Valid;
      else
         return Parameter_Validation_Status.Invalid;
      end if;
   end Validate_Parameters;

end Component.Att_Ref_Correction.Implementation;
