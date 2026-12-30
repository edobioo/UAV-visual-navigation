#include <iostream>
#include <cstring>
#include <stdio.h>
#include <limits>
#include <stdexcept>
#include <chrono>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include "gdal_priv.h"

#include "utils.hpp"
#include "dataset.hpp"
#include "camera.hpp"
#include "display.hpp"

using namespace cv;

int main(void)
{
/* ------------------------------------------------------------------------- */
   // Declarations
   // Eigen
   Eigen::Vector3d pos_enu(-500., 0., 100.);
   Eigen::Quaterniond q_enu_body(1., 0., 0., 0.);
   Eigen::Vector2d enu_origin(2628500.0, 1251500.0);

   // OpenCV
   Mat img_plane;

   // Objects
   WindowManager win_manager;

   // Paths
   std::string orthopath = 
      "./orthomaps/swissimage-dop10_2024_2628-1251_0.1_2056.tif";

/* ------------------------------------------------------------------------- */
   // Initialization
   try
   {
      // Orthomap
      Mat ortho = cv::imread(orthopath);
      if (ortho.empty())
         throw std::runtime_error("Reference orthomap is empty!\n");

      // Dataset
      Dataset ds1(orthopath);
      ds1.init();

      // Camera
      Camera cam;
      cam.init(&ds1, enu_origin);

/* ------------------------------------------------------------------------- */
      // Main body
      // Display reference map
      win_manager.show_once(ortho, "Reference");

      // Simulation loop
      const Eigen::DiagonalMatrix<double, 3> ts_mat(0.05, 0.05, 0.05);
      const Eigen::Vector3d vel_enu(20., 0., 0.);
      for (int i = 0; i < 600; i++)
      {
         // Camera model call
         const auto start = std::chrono::steady_clock::now();

         img_plane = cam.capture(pos_enu, q_enu_body);

         const auto end = std::chrono::steady_clock::now();
         const double elapsed_time = 
            std::chrono::duration<double, std::milli>(end - start).count();
         
         // Display rendered image
         win_manager.show_cyclic(img_plane, "Render");

         // Update state
         pos_enu += ts_mat * vel_enu;
      }
   }
   catch (const std::exception& error)
   {
      std::cerr << "Error: " << error.what() << "\n";
      return -1;
   }

/* ------------------------------------------------------------------------- */
   // End
   return 0;
}
