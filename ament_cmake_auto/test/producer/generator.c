#include <stdio.h>

// With ENABLE_EXPORTS, MinGW only creates an import library for an
// executable that exports a symbol.
#if defined(_WIN32) && defined(generator_EXPORTS)
__declspec(dllexport)
#endif
int main(int argc, char ** argv)
{
  FILE * file;
  if (argc != 2 || !(file = fopen(argv[1], "w"))) {
    return 1;
  }
  fputs("int generated(void) {return 42;}\n", file);
  return fclose(file) != 0;
}
