#include <gtest/gtest.h>

#include <grasp/core/obstaclefield.h>

#include <env/sdfmap.h>

namespace {

class MockField : public arc::ObstacleField {
public:
    bool ready() const override {
        return isReady;
    }

    bool query(const arc::Vec3d&, arc::Vec4d& linearization) const override {
        if (!inMap) {
            return false;
        }
        linearization = arc::Vec4d(distance, 2.0, 0.0, 0.0);
        return true;
    }

    bool isReady{true};
    bool inMap{true};
    double distance{0.2};
};

TEST(EsdfSamplerTest, ClipsDistanceAndNormalizesGradient) {
    MockField field;
    arc::EsdfSampler sampler;
    sampler.setField(&field);
    sampler.setBand(1.0);

    arc::Vec4d linearization;
    double distance = 0.0;
    ASSERT_TRUE(sampler.sample(arc::Vec3d::Zero(), linearization, distance));
    EXPECT_DOUBLE_EQ(distance, 0.2);
    EXPECT_DOUBLE_EQ(linearization[0], 0.2);
    EXPECT_DOUBLE_EQ(linearization[1], 1.0);
    EXPECT_DOUBLE_EQ(linearization[2], 0.0);
    EXPECT_DOUBLE_EQ(linearization[3], 0.0);
}

TEST(EsdfSamplerTest, ClipsDistanceToBand) {
    MockField field;
    field.distance = 5.0;
    arc::EsdfSampler sampler;
    sampler.setField(&field);
    sampler.setBand(1.0);

    arc::Vec4d linearization;
    double distance = 0.0;
    ASSERT_TRUE(sampler.sample(arc::Vec3d::Zero(), linearization, distance));
    EXPECT_DOUBLE_EQ(distance, 1.0);
    EXPECT_DOUBLE_EQ(linearization[0], 1.0);
}

TEST(EsdfSamplerTest, DisabledFieldReturnsFreeSpace) {
    arc::EsdfSampler sampler;
    sampler.setBand(1.0);

    arc::Vec4d linearization;
    double distance = 0.0;
    EXPECT_FALSE(sampler.sample(arc::Vec3d::Zero(), linearization, distance));
    EXPECT_DOUBLE_EQ(distance, 1.0);
    EXPECT_DOUBLE_EQ(linearization[0], 1.0);
    EXPECT_DOUBLE_EQ(linearization[1], 0.0);
}

TEST(EsdfSamplerTest, ExclusionZoneIsTreatedAsFree) {
    MockField field;
    arc::EsdfSampler sampler;
    sampler.setField(&field);
    sampler.setBand(1.0);
    sampler.setExclusion(arc::Vec3d(1.0, 0.0, 0.0), 0.4);

    arc::Vec4d linearization;
    double distance = 0.0;
    EXPECT_FALSE(sampler.sample(
        arc::Vec3d(1.1, 0.0, 0.0), linearization, distance));
    EXPECT_TRUE(sampler.sample(
        arc::Vec3d(0.0, 0.0, 0.0), linearization, distance));
}

TEST(EsdfSamplerTest, QueryFailureKeepsFreeSpace) {
    MockField field;
    field.inMap = false;
    arc::EsdfSampler sampler;
    sampler.setField(&field);
    sampler.setBand(1.0);

    arc::Vec4d linearization;
    double distance = 0.0;
    EXPECT_FALSE(sampler.sample(arc::Vec3d::Zero(), linearization, distance));
    EXPECT_DOUBLE_EQ(distance, 1.0);
    EXPECT_DOUBLE_EQ(linearization[0], 1.0);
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
    for (double y = -0.8; y <= 0.8; y += 0.05) {
        for (double z = 0.2; z <= 1.8; z += 0.05) {
            cloud.push_back(pcl::PointXYZ(1.0, y, z));
        }
    }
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