#define DOCTEST_CONFIG_IMPLEMENT
#include "doctest.h"

#include "core/log.h"

int main(int argc, char** argv) {
  hyperion::log::set_level(hyperion::LogLevel::Error);
  doctest::Context ctx;
  ctx.applyCommandLine(argc, argv);
  return ctx.run();
}
