#include "answer.h"

#if defined(EXPECT_HEADERS) && !defined(FROM_HEADERS)
#error "The imported library must propagate the interface compile definition"
#endif

int main(void)
{
  return answer() != 42;
}
