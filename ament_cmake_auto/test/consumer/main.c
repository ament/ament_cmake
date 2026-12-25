#include "answer.h"

#if defined(EXPECT_HEADERS) && !defined(FROM_HEADERS)
#error "The imported library must propagate the interface compile definition"
#endif

#ifdef EXPECT_GENERATED
int generated(void);
#else
static int generated(void) {return 42;}
#endif

int main(void)
{
  return answer() != 42 || generated() != 42;
}
