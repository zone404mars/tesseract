#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <cmath>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/bullet/bullet_discrete_simple_manager.h>
#include <tesseract/collision/bullet/bullet_discrete_bvh_manager.h>
#include <tesseract/collision/fcl/fcl_discrete_managers.h>
#include <tesseract/collision/common.h>
#include <tesseract/geometry/geometries.h>

using namespace tesseract::collision;

namespace
{
/// @brief Cube unite centre sur l'origine, en maillage de 12 triangles.
///
/// Un maillage (et non une primitive Box) passe par le compound de triangles de Bullet,
/// donc par le test de boites de MyIntersect.
CollisionShapePtr makeCubeMesh()
{
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>();
  for (int i = 0; i < 8; ++i)
  {
    vertices->emplace_back((i & 1) ? 0.5 : -0.5, (i & 2) ? 0.5 : -0.5, (i & 4) ? 0.5 : -0.5);
  }
  // Deux triangles par face, sommets numerotes par les bits x, y, z.
  const std::vector<int> triangles{ 0, 2, 1, 1, 2, 3, 4, 5, 6, 5, 7, 6, 0, 1, 4, 1, 5, 4,
                                    2, 6, 3, 3, 6, 7, 0, 4, 2, 2, 4, 6, 1, 3, 5, 3, 7, 5 };
  auto faces = std::make_shared<Eigen::VectorXi>(4 * 12);
  for (int t = 0; t < 12; ++t)
  {
    (*faces)[4 * t] = 3;
    for (int k = 0; k < 3; ++k)
    {
      (*faces)[4 * t + 1 + k] = triangles[static_cast<std::size_t>(3 * t + k)];
    }
  }
  return std::make_shared<tesseract::geometry::Mesh>(vertices, faces);
}

/// @brief Ajoute les deux cubes "fixed" et "rotated" au gestionnaire et les rend actifs.
void addCubes(DiscreteContactManager& checker)
{
  const tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject("fixed", 0, CollisionShapesConst{ makeCubeMesh() }, poses);
  checker.addCollisionObject("rotated", 0, CollisionShapesConst{ makeCubeMesh() }, poses);
  checker.setActiveCollisionObjects({ "fixed", "rotated" });
}

/// @brief Place le cube tourne de 45 degres autour de z, centre en (offset, offset, 0).
///
/// L'arete verticale du cube fixe en (0.5, 0.5) fait face a une face du cube tourne,
/// a la distance (2 * offset - 0.5 * sqrt(2) - 1) / sqrt(2). Pour offset dans
/// ]0.854, 1.207[, les cubes sont separes alors que la boite alignee du cube tourne
/// recouvre le cube fixe : seul le test des boites orientees les distingue.
void placeRotatedCube(DiscreteContactManager& checker, double offset)
{
  tesseract::common::TransformMap location;
  location["fixed"] = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d rotated = Eigen::Isometry3d::Identity();
  rotated.linear() = Eigen::AngleAxisd(M_PI / 4.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  rotated.translation() = Eigen::Vector3d(offset, offset, 0.0);
  location["rotated"] = rotated;
  checker.setCollisionObjectsTransform(location);
}

/// @brief Distance attendue entre les deux cubes pour un decalage donne.
double expectedDistance(double offset) { return (2.0 * offset - 0.5 * std::sqrt(2.0) - 1.0) / std::sqrt(2.0); }

/// @brief Verifie, pour plusieurs decalages, que le contact apparait exactement quand la
/// distance est sous le seuil, avec la bonne distance.
void runTest(DiscreteContactManager& checker)
{
  addCubes(checker);
  for (const double offset : { 0.90, 1.00, 1.10, 1.19 })
  {
    const double distance = expectedDistance(offset);
    placeRotatedCube(checker, offset);
    for (const double threshold : { distance - 0.02, distance + 0.02 })
    {
      checker.setCollisionMarginData(CollisionMarginData(threshold));
      ContactResultMap result;
      checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
      ContactResultVector contacts;
      result.flattenMoveResults(contacts);
      if (threshold < distance)
      {
        EXPECT_TRUE(contacts.empty()) << "offset " << offset << ", seuil " << threshold;
        continue;
      }
      ASSERT_EQ(contacts.size(), 1U) << "offset " << offset << ", seuil " << threshold;
      EXPECT_NEAR(contacts[0].distance, distance, 1e-4) << "offset " << offset;
    }
  }
}
}  // namespace

TEST(TesseractCollisionUnit, BulletDiscreteSimpleCollisionMeshMeshRotatedUnit)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  runTest(checker);
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHCollisionMeshMeshRotatedUnit)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  runTest(checker);
}

TEST(TesseractCollisionUnit, FCLDiscreteBVHCollisionMeshMeshRotatedUnit)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  runTest(checker);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
