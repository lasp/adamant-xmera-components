with Interfaces;
with Packed_F32x3.Validation;

package body Non_Finite_Staging is

   function Is_Rejected return Boolean is
      -- Positive infinity in the first element, as it is stored.
      Bytes : constant Packed_F32x3.Serialization.Byte_Array := [16#7F#, 16#80#, 16#00#, 16#00#, others => 0];
      Ignore_Errant_Field : Interfaces.Unsigned_32;
   begin
      return not Packed_F32x3.Validation.Valid (Bytes, Ignore_Errant_Field);
   end Is_Rejected;

end Non_Finite_Staging;
