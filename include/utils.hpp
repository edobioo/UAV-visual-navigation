#pragma once
#include <cstring>
#include <string>

#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include "gdal_priv.h"

void dataset_open(const std::string& filename, 
                  GDALDatasetUniquePtr& ptr);


