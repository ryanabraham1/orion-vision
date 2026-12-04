#define DOCTEST_CONFIG_IMPLEMENT
#include "doctest.h"

#include "core/log.h"

int main(int argc, char** argv) {
  orion::log::set_level(orion::LogLevel::Error);
  doctest::Context ctx;
  ctx.applyCommandLine(argc, argv);
  return ctx.run();
}
