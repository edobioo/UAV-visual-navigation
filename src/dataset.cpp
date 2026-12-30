#include "dataset.hpp"

#include <stdexcept>
#include <stdio.h>

Dataset::Dataset(const std::string& filename)
{
   // Create pointer to dataset
   GDALAllRegister();
   m_ptr_ds = GDALDatasetUniquePtr(GDALDataset::FromHandle(
                                   GDALOpen(filename.c_str(), 
                                   GA_ReadOnly)));

   // Create pointer to WGS84 for conversion
   // Coordinate Reference System (CRS) of dataset
   const OGRSpatialReference* ds_crs = m_ptr_ds->GetSpatialRef();
   if (!ds_crs)
      throw std::runtime_error("CRS of dataset not valid!\n");

   // Create a copy of crs
   OGRSpatialReference copy_crs(*ds_crs);

   // WGS84
   OGRSpatialReference wgs84;
   if (wgs84.importFromEPSG(4326) != OGRERR_NONE)
      throw std::runtime_error("Can't create WGS84 object!\n");

   // Set coordinate conventions for the conversions
   // Original dataset data [m, m] (East, North)
   copy_crs.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
   // WGS84 object [deg, deg] (lon, lat)
   wgs84.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);

   // Assign to pointer the converter to WGS84
   m_ptr_wgs84.reset(OGRCreateCoordinateTransformation(&copy_crs, &wgs84));
   if (!m_ptr_wgs84)
      throw std::runtime_error("Failed to create converter to WGS84!\n");

   // Compute geotransform from dataset
   if (m_ptr_ds->GetGeoTransform(m_gt) != CE_None)
      throw std::runtime_error("Error in computing GeoTransform!\n");
}

void Dataset::init(void)
{
   // Initialize wrapper members
   compute_dimensions();
   compute_corners();

   // Expose orthoimage as public output member
   o_orthoimg.create(m_rows, m_cols, CV_8UC3);
   int bands[] = {3, 2, 1};

   const CPLErr status = m_ptr_ds->RasterIO(
         GF_Read, 0, 0, m_cols, m_rows,
         o_orthoimg.data, m_cols, m_rows,
         GDT_Byte, 3, bands, 
         3, static_cast<GSpacing>(o_orthoimg.step[0]),
         1, nullptr);

   if (status != CE_None)
      throw std::runtime_error("Could not save the orthoimg in DS wrapper!\n");
}

void Dataset::compute_dimensions(void)
{
   // Pixel resolution
   o_px_width = m_gt[1];
   o_px_height = m_gt[5];

   // Size
   m_rows = m_ptr_ds->GetRasterYSize();
   m_cols = m_ptr_ds->GetRasterXSize();
}

void Dataset::compute_corners(void)
{
   // Corners [m]
   // N - W
   o_north_west[0] = m_gt[0];
   o_north_west[1] = m_gt[3];
   
   // N - E
   o_north_east[0] = o_north_west[0] + m_cols * o_px_width;
   o_north_east[1] = o_north_west[1];

   // S - W
   o_south_west[0] = o_north_west[0];
   o_south_west[1] = o_north_west[1] + m_rows * o_px_height;

   // S - E
   o_south_east[0] = o_south_west[0] + m_cols * o_px_width;
   o_south_east[1] = o_south_west[1];
}

void Dataset::cell_from_position(const Eigen::Vector2d& position,
                                 int* row, int* col)
{
   const double x_corner = m_gt[0];
   const double y_corner = m_gt[3];

   *col = std::floor((position[0] - x_corner) / o_px_width);
   *row = std::floor((position[1] - y_corner) / o_px_height);
}

