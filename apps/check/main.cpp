#include "app.hpp"
#include "rdk/drivers/register_all.hpp"

int main(int argc, char** argv) {
  rdk::drivers::register_all();
  return rdk::app::run_check(argc, argv);
}
