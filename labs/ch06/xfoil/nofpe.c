/* XFOIL (Debian build) is compiled with floating-point traps switched on,
   which makes it crash with SIGFPE on harmless operations. Preloading this
   library replaces the gfortran routine that switches the traps on with one
   that does nothing. Build: gcc -shared -fPIC -o nofpe.so nofpe.c */
void _gfortran_set_fpe(int flags) { (void)flags; }
