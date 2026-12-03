#include "app.hpp"
#include "rdk/drivers/register_all.hpp"
#include "rdk/nav_builtin/builtin.hpp"

int main(int argc, char** argv) {
  rdk::drivers::register_all();
  rdk::nav_builtin::register_navigation();
  return rdk::app::run_robot(argc, argv);
}
