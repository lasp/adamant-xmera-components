pragma Ada_2012;

pragma Style_Checks (Off);
pragma Warnings (Off, "-gnatwu");

with Interfaces.C;
with Att_Ref.C;
with Att_Ref_Correction_Enums;
with Packed_F32x3_Record.C;

package Att_Ref_Correction_Algorithm_C is

   --* Opaque handle for an AttRefCorrectionAlgorithm instance.
   type Att_Ref_Correction_Algorithm is limited private;
   type Att_Ref_Correction_Algorithm_Access is access all Att_Ref_Correction_Algorithm;

   --* @brief Report whether a configuration would be accepted by Create/Set_Config.
   --* @param Sigma_Rr0 [-] Fixed rotation of the output reference R relative to the input
   --*                      reference R0; must be finite.
   --* @param Direction [-] Direct applies Sigma_Rr0, Transposed applies the transpose of its DCM.
   --* @return True if the configuration is valid. Never throws, so it can guard the
   --* throwing Create/Set_Config from an invalid configuration.
   function Validate_Config
     (Sigma_Rr0 : access constant Packed_F32x3_Record.C.U_C;
      Direction : Att_Ref_Correction_Enums.Correction_Direction.C.E_C)
     return Interfaces.C.C_bool
     with Import        => True,
          Convention    => C,
          External_Name => "AttRefCorrectionAlgorithm_validateConfig";

   --* @brief Construct a new AttRefCorrectionAlgorithm from a configuration.
   --* Validate the values with Validate_Config before calling; throws on invalid input.
   --* The parameters are as for Validate_Config.
   --* @return The new algorithm instance, which must be released with Destroy.
   function Create
     (Sigma_Rr0 : access constant Packed_F32x3_Record.C.U_C;
      Direction : Att_Ref_Correction_Enums.Correction_Direction.C.E_C)
     return Att_Ref_Correction_Algorithm_Access
     with Import        => True,
          Convention    => C,
          External_Name => "AttRefCorrectionAlgorithm_create";

   --* @brief Destroy an AttRefCorrectionAlgorithm.
   --* @param Self The algorithm instance to destroy.
   procedure Destroy
     (Self : Att_Ref_Correction_Algorithm_Access)
     with Import        => True,
          Convention    => C,
          External_Name => "AttRefCorrectionAlgorithm_destroy";

   --* @brief Apply a new configuration (validated; throws on invalid input). The new
   --* rotation applies at the next update. The parameters are as for Validate_Config.
   --* @param Self The algorithm instance.
   procedure Set_Config
     (Self      : Att_Ref_Correction_Algorithm_Access;
      Sigma_Rr0 : access constant Packed_F32x3_Record.C.U_C;
      Direction : Att_Ref_Correction_Enums.Correction_Direction.C.E_C)
     with Import        => True,
          Convention    => C,
          External_Name => "AttRefCorrectionAlgorithm_setConfig";

   --* @brief Apply the fixed rotation to the input reference frame.
   --* @param Self          The algorithm instance.
   --* @param Att_Ref_Input Input reference frame R0: attitude, rate, and acceleration relative to
   --*                      inertial. AttRefCorrectionAttRef_c has the same layout as
   --*                      AttRefMsgF32Payload, so the reference record crosses directly.
   --* @return Output reference frame R: attitude, rate, and acceleration relative to inertial.
   --*         The result has the same layout, so it is the reference record.
   function Update
     (Self          : Att_Ref_Correction_Algorithm_Access;
      Att_Ref_Input : access constant Att_Ref.C.U_C)
     return Att_Ref.C.U_C
     with Import        => True,
          Convention    => C,
          External_Name => "AttRefCorrectionAlgorithm_update";

private

   -- Private representation: opaque null record
   type Att_Ref_Correction_Algorithm is null record;

end Att_Ref_Correction_Algorithm_C;

pragma Style_Checks (On);
pragma Warnings (On, "-gnatwu");
