#include "utils.hpp"

void open_dataset(const std::string& filename,
                  GDALDatasetUniquePtr& ptr)
{
   GDALAllRegister();
   ptr = GDALDatasetUniquePtr(GDALDataset::FromHandle(
                              GDALOpen(filename.c_str(), GA_ReadOnly)));
}

