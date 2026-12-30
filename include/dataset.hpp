#ifndef DATASET_HPP
#define DATASET_HPP

#include <opencv2/core.hpp>
#include <ogr_spatialref.h>
#include "gdal_priv.h"

#include <Eigen/Dense>

#include <cstring>
#include <memory>

/* Dataset class to handle raster data */

class Dataset
{
   private:
      // Pointers
      GDALDatasetUniquePtr m_ptr_ds;
      std::unique_ptr<OGRCoordinateTransformation, 
                      decltype(&OGRCoordinateTransformation::DestroyCT)> 
                         m_ptr_wgs84{
                           nullptr, &OGRCoordinateTransformation::DestroyCT
                         };

      // Geotransform
      double m_gt[6]{};

      // Map size and resolution
      int m_rows{};
      int m_cols{};

   public:
      // Public output data
      // Orthoimage
      cv::Mat o_orthoimg;
      // Size
      double o_px_width{};
      double o_px_height{};
      // Corners
      double o_north_west[2] = {};
      double o_north_east[2] = {};
      double o_south_west[2] = {};
      double o_south_east[2] = {};

      // Constructor
      Dataset(const std::string& filename);
      
      void init(void);
      void compute_dimensions(void);
      void compute_corners(void);
      void cell_from_position(const Eigen::Vector2d& position,
                              int* row, int* col);
};

#endif // DATASET_HPP
