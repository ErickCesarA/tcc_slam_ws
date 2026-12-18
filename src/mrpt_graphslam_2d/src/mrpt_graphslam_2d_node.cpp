// Copyright (c) 2024-2026, Jose Luis Blanco-Claraco.
//
// Use of this source code is governed by a BSD-style
// license that can be found in the LICENSE file or at
// https://developers.google.com/open-source/licenses/bsd

/* +---------------------------------------------------------------------------+
   |                     Mobile Robot Programming Toolkit (MRPT)               |
   |                          http://www.mrpt.org/                             |
   |                                                                           |
   | Copyright (c) 2005-2016, Individual contributors, see AUTHORS file        |
   | See: http://www.mrpt.org/Authors - All rights reserved.                   |
   | Released under BSD License. See details in http://www.mrpt.org/License    |
   +---------------------------------------------------------------------------+
 */

// MRPT headers
#include <mrpt/random.h>
#include <cstdint>
#include <stdexcept>
#include "mrpt_graphslam_2d/mrpt3_compat.hpp"
#include <mrpt/system/COutputLogger.h>
#include <mrpt/graphslam/CGraphSlamEngine.h>
#include <mrpt/system/string_utils.h>

#include <cstdlib>
#include <cstring>

#include <chrono>
// ROS 2 headers
#include "mrpt_graphslam_2d/CGraphSlamHandler_ROS.h"

using namespace mrpt;
using namespace mrpt::poses;
using namespace mrpt::obs;
using namespace mrpt::system;
using namespace mrpt::graphs;
using namespace mrpt::math;
using namespace mrpt::opengl;
using namespace mrpt::graphslam;
using namespace mrpt::graphslam::deciders;
using namespace mrpt::graphslam::optimizers;
using namespace mrpt::graphslam::apps;

using namespace std;

/** Main function of the mrpt_graphslam_2d ROS 2 application */
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  COutputLogger logger;
  logger.setLoggerName("mrpt_graphslam_2d");
  logger.logFmt(LVL_WARN, "Initializing mrpt_graphslam_2d node...\n");

  try {
                // Initialization
    TUserOptionsChecker_ROS<CNetworkOfPoses2DInf> options_checker;
    auto graphslam_node =
      std::make_shared<CGraphSlamHandler_ROS<CNetworkOfPoses2DInf>>(
                                &logger, &options_checker);

    const auto seed = graphslam_node->declare_parameter<int64_t>("random_seed", 0);
    if (seed < 0 || seed > 4294967295LL) {
      throw std::runtime_error("random_seed fora de uint32");
    }
    mrpt::random::getRandomGenerator().randomize(static_cast<uint32_t>(seed));
    RCLCPP_INFO(graphslam_node->get_logger(), "TCC GraphSLAM random_seed=%u", static_cast<uint32_t>(seed));
    graphslam_node->readParams();
    graphslam_node->initEngine_ROS();
    graphslam_node->setupComm();

                // print the parameters just for verification
    graphslam_node->printParams();
    
    // Publicar periodicamente os resultados do GraphSLAM.
    auto publish_timer = graphslam_node->create_wall_timer(
      std::chrono::milliseconds(50),
      [graphslam_node]() {
          graphslam_node->usePublishersBroadcasters();
      }
    );

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(graphslam_node);
    executor.spin();
  } catch (exception & e) {
    RCLCPP_ERROR(
                        rclcpp::get_logger("mrpt_graphslam_2d"),
                        "Finished with a (known) exception!\n%s", e.what());
    return EXIT_FAILURE;
  } catch (...) {
    RCLCPP_ERROR(
                        rclcpp::get_logger("mrpt_graphslam_2d"),
                        "Finished with an unknown exception!");
    return EXIT_FAILURE;
  }

  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
