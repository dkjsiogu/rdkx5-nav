#include "rdk/drivers/register_all.hpp"

#include "rdk/drivers/replay.hpp"
#include "rdk/drivers/serial_chassis.hpp"
#include "rdk/drivers/sim.hpp"
#include "rdk/drivers/witmotion.hpp"
#ifdef RDK_HAVE_YDLIDAR
#include "rdk/drivers/ydlidar.hpp"
#endif
#ifdef RDK_HAVE_OPENNI
#include "rdk/drivers/openni_depth.hpp"
#endif

namespace rdk::drivers {

void register_all() {
  sim::register_drivers();
  replay::register_drivers();
  witmotion::register_drivers();
  serial_chassis::register_drivers();
#ifdef RDK_HAVE_YDLIDAR
  ydlidar::register_drivers();
#endif
#ifdef RDK_HAVE_OPENNI
  openni_depth::register_drivers();
#endif
}

}  // namespace rdk::drivers
