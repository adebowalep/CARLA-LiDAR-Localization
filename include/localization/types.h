// Point-cloud type aliases shared by the localization library.
#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace loc {

using PointType = pcl::PointXYZ;
using Cloud = pcl::PointCloud<PointType>;

}  // namespace loc
