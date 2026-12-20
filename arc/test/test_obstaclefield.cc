#include <base/iarc.h>
#include <gtest/gtest.h>

#include <env/pointfilter.h>
#include <env/sdfmap.h>

namespace {

arc::MapParams makeWallMapParams() {
    arc::MapParams config;
    config.size = arc::Vec3d(4.0, 4.0, 3.0);
    config.origin = arc::Vec3d(-2.0, -2.0, 0.0);
    config.boxMin = config.origin;
    config.boxMax = config.origin + config.size;
    config.resolution = 0.1;
    config.inflation = 0.0;
    config.maxRayLength = 3.0;
    config.updateDerived();
    return config;
}

void fillWallCloud(pcl::PointCloud<pcl::PointXYZ>& cloud) {
    for (double y = -0.8; y <= 0.8; y += 0.05) {
        for (double z = 0.2; z <= 1.8; z += 0.05) {
            cloud.push_back(pcl::PointXYZ(1.0, y, z));
        }
    }
}

TEST(PointFilterTest, FiltersWorldCloudByRangeHeightAndResolution) {
    arc::PointFilter filter;
    filter.minRange = 0.5;
    filter.maxRange = 2.6;
    filter.minHeight = -0.5;
    filter.maxHeight = 1.5;
    filter.pointResolution = 0.2;
    filter.maxPoints = 10;

    pcl::PointCloud<pcl::PointXYZ> cloud;
    cloud.push_back(pcl::PointXYZ(0.1, 0.0, 0.1));
    cloud.push_back(pcl::PointXYZ(3.0, 0.0, 0.5));
    cloud.push_back(pcl::PointXYZ(1.0, 0.0, -1.0));
    cloud.push_back(pcl::PointXYZ(1.0, 0.0, 2.0));
    cloud.push_back(pcl::PointXYZ(1.0, 0.0, 1.0));
    cloud.push_back(pcl::PointXYZ(1.05, 0.05, 1.0));
    cloud.push_back(pcl::PointXYZ(0.0, 1.5, 1.0));

    pcl::PointCloud<pcl::PointXYZ> filtered;
    EXPECT_EQ(filter.filter(cloud, arc::Vec3d::Zero(), Eigen::Quaterniond::Identity(), true, filtered), 2U);
    EXPECT_EQ(filtered.size(), 2U);
}

TEST(PointFilterTest, TransformsSensorFrameAndCapsPoints) {
    arc::PointFilter filter;
    filter.minRange = 0.1;
    filter.maxRange = 2.0;
    filter.minHeight = -1.0;
    filter.maxHeight = 2.0;
    filter.pointResolution = 0.1;
    filter.maxPoints = 2;

    pcl::PointCloud<pcl::PointXYZ> cloud;
    cloud.push_back(pcl::PointXYZ(0.5, 0.0, 0.0));
    cloud.push_back(pcl::PointXYZ(0.1, 0.1, 0.0));
    cloud.push_back(pcl::PointXYZ(1.5, 0.0, 0.0));

    pcl::PointCloud<pcl::PointXYZ> filtered;
    EXPECT_EQ(filter.filter(cloud, arc::Vec3d(1.0, 0.0, 0.0), Eigen::Quaterniond::Identity(), false, filtered), 2U);
    ASSERT_EQ(filtered.size(), 2U);
    EXPECT_NEAR(filtered.points[0].x, 1.5, 1e-5);
    EXPECT_NEAR(filtered.points[1].x, 1.1, 1e-5);
}

TEST(SdfMapTest, ConfigConstructorDistanceFieldAroundWall) {
    const arc::MapParams config = makeWallMapParams();
    arc::SdfMap map(config);
    EXPECT_DOUBLE_EQ(map.params().resolution, 0.1);
    EXPECT_FALSE(map.ready());
    pcl::PointCloud<pcl::PointXYZ> cloud;
    fillWallCloud(cloud);
    map.updateFramePoints(cloud, cloud.size(), arc::Vec3d(0.0, 0.0, 1.0));
    EXPECT_FALSE(map.ready());
    map.updateESDF();
    EXPECT_TRUE(map.ready());
    arc::Vec3d gradient;
    const double distance = map.getDistWithGrad(arc::Vec3d(0.5, 0.0, 1.0), gradient);
    EXPECT_NEAR(distance, 0.5, 0.15);
    EXPECT_GT(gradient.norm(), 0.5);

    arc::Vec4d linearization;
    ASSERT_TRUE(map.sample(arc::Vec3d(0.5, 0.0, 1.0), 1.0, linearization));
    EXPECT_GT(linearization[0], 0.0);
    EXPECT_LE(linearization[0], 1.0);
    EXPECT_NEAR(linearization.tail<3>().norm(), 1.0, 1e-6);

    ASSERT_TRUE(map.sample(arc::Vec3d(0.5, 0.0, 1.0), 0.2, linearization));
    EXPECT_DOUBLE_EQ(linearization[0], 0.2);
}

TEST(SdfMapTest, SampleReturnsFreeSpaceWhenNotReadyOrOutside) {
    const arc::MapParams config = makeWallMapParams();
    arc::SdfMap map(config);
    arc::Vec4d linearization;
    EXPECT_FALSE(map.sample(arc::Vec3d(0.5, 0.0, 1.0), 1.0, linearization));
    EXPECT_DOUBLE_EQ(linearization[0], 1.0);
    EXPECT_DOUBLE_EQ(linearization[1], 0.0);

    pcl::PointCloud<pcl::PointXYZ> cloud;
    fillWallCloud(cloud);
    map.updateFramePoints(cloud, cloud.size(), arc::Vec3d(0.0, 0.0, 1.0));
    map.updateESDF();
    ASSERT_TRUE(map.ready());
    EXPECT_FALSE(map.sample(arc::Vec3d(10.0, 0.0, 1.0), 0.7, linearization));
    EXPECT_DOUBLE_EQ(linearization[0], 0.7);
    EXPECT_DOUBLE_EQ(linearization[1], 0.0);
}

TEST(SdfMapTest, DistanceFieldAroundWall) {
    rclcpp::init(0, nullptr);
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        {"sdfmap.xlen", 4.0},
        {"sdfmap.ylen", 4.0},
        {"sdfmap.zlen", 3.0},
        {"sdfmap.groundHeight", 0.0},
        {"sdfmap.resolution", 0.1},
        {"sdfmap.inflation", 0.0},
        {"sdfmap.maxRayLength", 3.0},
        {"sdfmap.phit", 0.7},
        {"sdfmap.pmiss", 0.3},
        {"sdfmap.pmin", 0.12},
        {"sdfmap.pmax", 0.9},
        {"sdfmap.pocc", 0.8},
    });
    auto node = std::make_shared<rclcpp::Node>("test_sdfmap", options);
    arc::SdfMap map(node);

    pcl::PointCloud<pcl::PointXYZ> cloud;
    fillWallCloud(cloud);
    const arc::Vec3d sensor(0.0, 0.0, 1.0);
    map.updateFramePoints(cloud, cloud.size(), sensor);
    map.updateESDF();

    arc::Vec3d gradient;
    const double distance = map.getDistWithGrad(
        arc::Vec3d(0.5, 0.0, 1.0), gradient);
    EXPECT_NEAR(distance, 0.5, 0.15);
    EXPECT_GT(gradient.norm(), 0.5);
    rclcpp::shutdown();
}

} // namespace