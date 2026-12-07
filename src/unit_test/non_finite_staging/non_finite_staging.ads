-- Unit test support for parameter rejection tests that stage a non-finite float.
--
-- TODO: Remove this package and its uses once the Linux unit tests run on a native
-- compiler with the fix. Native GNAT through GCC 16 evaluates 'Valid for a floating
-- point element of an array with reverse scalar storage order on its stored bytes,
-- before putting them in native order, so a non-finite element is seen as valid.
-- This is fixed on the GCC master branch by commit 60f5887173a4, "ada: Fix bogus
-- validity check failure for FP component of array with reverse SSO". The first
-- release expected to carry it is GCC 17, in spring 2027.
package Non_Finite_Staging is

   -- True when a test must assert that staging rejects a non-finite element of a
   -- packed float array, which is the correct behavior. On Linux this is False
   -- while the native compiler has the bug described above. On a cross target it
   -- is always True, so a cross compiler with the bug fails the test.
   function Is_Rejected return Boolean;

end Non_Finite_Staging;
