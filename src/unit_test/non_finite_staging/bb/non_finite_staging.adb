package body Non_Finite_Staging is

   -- A cross target is not excused: its tests always assert the rejection.
   function Is_Rejected return Boolean is (True);

end Non_Finite_Staging;
