// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, The OpenROAD Authors

#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <ios>
#include <iterator>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "gpl/Replace.h"
#include "gtest/gtest.h"
#include "odb/db.h"
#include "odb/dbTypes.h"
#include "odb/geom.h"
#include "openroad/gpl/src/placerBase.h"
#include "tst/db_fixture.h"

namespace gpl {
namespace {

struct MasterTypeCase
{
  odb::dbMasterType::Value type;
  // Whether an instance of this master stands in a row, and therefore has to
  // be part of the placer's world.  Mirrors dbMaster::isCoreAutoPlaceable().
  bool occupies_a_site;
};

// Every dbMasterType, classified.  Core cells, macros and the row based
// endcaps take up a site; the pad ring (pads, bumps, rings and the pre-LEF58
// ENDCAP corner classes, which sit outside the core) does not.
constexpr MasterTypeCase kMasterTypes[] = {
    {.type = odb::dbMasterType::COVER, .occupies_a_site = false},
    {.type = odb::dbMasterType::COVER_BUMP, .occupies_a_site = false},
    {.type = odb::dbMasterType::RING, .occupies_a_site = false},
    {.type = odb::dbMasterType::BLOCK, .occupies_a_site = true},
    {.type = odb::dbMasterType::BLOCK_BLACKBOX, .occupies_a_site = true},
    {.type = odb::dbMasterType::BLOCK_SOFT, .occupies_a_site = true},
    {.type = odb::dbMasterType::PAD, .occupies_a_site = false},
    {.type = odb::dbMasterType::PAD_INPUT, .occupies_a_site = false},
    {.type = odb::dbMasterType::PAD_OUTPUT, .occupies_a_site = false},
    {.type = odb::dbMasterType::PAD_INOUT, .occupies_a_site = false},
    {.type = odb::dbMasterType::PAD_POWER, .occupies_a_site = false},
    {.type = odb::dbMasterType::PAD_SPACER, .occupies_a_site = false},
    {.type = odb::dbMasterType::PAD_AREAIO, .occupies_a_site = false},
    {.type = odb::dbMasterType::CORE, .occupies_a_site = true},
    {.type = odb::dbMasterType::CORE_FEEDTHRU, .occupies_a_site = true},
    {.type = odb::dbMasterType::CORE_TIEHIGH, .occupies_a_site = true},
    {.type = odb::dbMasterType::CORE_TIELOW, .occupies_a_site = true},
    {.type = odb::dbMasterType::CORE_SPACER, .occupies_a_site = true},
    {.type = odb::dbMasterType::CORE_ANTENNACELL, .occupies_a_site = true},
    // gf180's TAP_TAPCELL_ROW_* cells (__filltie).
    {.type = odb::dbMasterType::CORE_WELLTAP, .occupies_a_site = true},
    {.type = odb::dbMasterType::ENDCAP, .occupies_a_site = true},
    // gf180's PHY_EDGE_ROW_* cells (__endcap).
    {.type = odb::dbMasterType::ENDCAP_PRE, .occupies_a_site = true},
    {.type = odb::dbMasterType::ENDCAP_POST, .occupies_a_site = true},
    {.type = odb::dbMasterType::ENDCAP_TOPLEFT, .occupies_a_site = false},
    {.type = odb::dbMasterType::ENDCAP_TOPRIGHT, .occupies_a_site = false},
    {.type = odb::dbMasterType::ENDCAP_BOTTOMLEFT, .occupies_a_site = false},
    {.type = odb::dbMasterType::ENDCAP_BOTTOMRIGHT, .occupies_a_site = false},
    // The LEF58 endcaps, as emitted by tap's place_endcaps.
    {
        .type = odb::dbMasterType::ENDCAP_LEF58_BOTTOMEDGE,
        .occupies_a_site = true,
    },
    {.type = odb::dbMasterType::ENDCAP_LEF58_TOPEDGE, .occupies_a_site = true},
    {.type = odb::dbMasterType::ENDCAP_LEF58_LEFTEDGE, .occupies_a_site = true},
    {
        .type = odb::dbMasterType::ENDCAP_LEF58_RIGHTEDGE,
        .occupies_a_site = true,
    },
    {
        .type = odb::dbMasterType::ENDCAP_LEF58_RIGHTBOTTOMEDGE,
        .occupies_a_site = true,
    },
    {
        .type = odb::dbMasterType::ENDCAP_LEF58_LEFTBOTTOMEDGE,
        .occupies_a_site = true,
    },
    {
        .type = odb::dbMasterType::ENDCAP_LEF58_RIGHTTOPEDGE,
        .occupies_a_site = true,
    },
    {
        .type = odb::dbMasterType::ENDCAP_LEF58_LEFTTOPEDGE,
        .occupies_a_site = true,
    },
    {
        .type = odb::dbMasterType::ENDCAP_LEF58_RIGHTBOTTOMCORNER,
        .occupies_a_site = true,
    },
    {
        .type = odb::dbMasterType::ENDCAP_LEF58_LEFTBOTTOMCORNER,
        .occupies_a_site = true,
    },
    {
        .type = odb::dbMasterType::ENDCAP_LEF58_RIGHTTOPCORNER,
        .occupies_a_site = true,
    },
    {
        .type = odb::dbMasterType::ENDCAP_LEF58_LEFTTOPCORNER,
        .occupies_a_site = true,
    },
};

// dbMasterType::getString() with the spaces gtest does not allow in a test
// name turned into underscores: "CORE SPACER" -> "CORE_SPACER".
std::string testName(odb::dbMasterType::Value type)
{
  std::string name = odb::dbMasterType(type).getString();
  for (char& c : name) {
    if (c == ' ') {
      c = '_';
    }
  }
  return name;
}

// A bare core: kRows rows of kRowSites sites, plus one movable core cell so
// the block is never instance-less.
class PlacerBaseTest : public tst::DbFixture
{
 protected:
  static constexpr int kDbuPerMicron = 1000;
  static constexpr int kSiteWidth = 200;
  static constexpr int kRowHeight = 2000;
  static constexpr int kRowSites = 100;
  static constexpr int kRows = 10;
  // Two sites wide, one row tall: the shape of gf180's __endcap.
  static constexpr int kEndcapWidth = 2 * kSiteWidth;

  void SetUp() override
  {
    db_->setDbuPerMicron(kDbuPerMicron);
    odb::dbTech* tech = odb::dbTech::create(db_.get(), "tech");
    odb::dbTechLayer::create(tech, "metal1", odb::dbTechLayerType::ROUTING);

    lib_ = odb::dbLib::create(db_.get(), "lib", tech);
    site_ = odb::dbSite::create(lib_, "site");
    site_->setWidth(kSiteWidth);
    site_->setHeight(kRowHeight);
    site_->setClass(odb::dbSiteClass::CORE);

    odb::dbChip* chip = odb::dbChip::create(db_.get(), tech);
    block_ = odb::dbBlock::create(chip, "top");
    // One row of margin around the core so the die contains it.
    block_->setDieArea(odb::Rect(
        0, 0, (kRowSites + 2) * kSiteWidth, (kRows + 2) * kRowHeight));
    for (int row = 0; row < kRows; ++row) {
      odb::dbRow::create(block_,
                         ("row" + std::to_string(row)).c_str(),
                         site_,
                         kSiteWidth,
                         (row + 1) * kRowHeight,
                         odb::dbOrientType::R0,
                         odb::dbRowDir::HORIZONTAL,
                         kRowSites,
                         kSiteWidth);
    }
    block_->setCoreArea(block_->computeCoreArea());

    // A movable core cell, so the block is never instance-less.
    odb::dbInst* core = odb::dbInst::create(
        block_, makeMaster("core_cell", odb::dbMasterType::CORE), "u_core");
    core->setLocation(kSiteWidth * 10, kRowHeight * 5);
    core->setPlacementStatus(odb::dbPlacementStatus::PLACED);
  }

  // Debug aid for a fixture-built design, which no .def/.odb on disk holds:
  //   OR_TEST_DUMP_DB=/tmp/x.odb ./placer_base_test --gtest_filter=<one case>
  //   openroad -gui -no_init  ->  read_db /tmp/x.odb
  void TearDown() override
  {
    const char* path = std::getenv("OR_TEST_DUMP_DB");
    if (path != nullptr) {
      std::ofstream out(path, std::ios::binary);
      db_->write(out);
    }
  }

  odb::dbMaster* makeMaster(const char* name, odb::dbMasterType::Value type)
  {
    odb::dbMaster* master = odb::dbMaster::create(lib_, name);
    master->setType(odb::dbMasterType(type));
    master->setWidth(2 * kSiteWidth);
    master->setHeight(kRowHeight);
    master->setSite(site_);
    master->setFrozen();
    return master;
  }

  odb::dbLib* lib_ = nullptr;
  odb::dbSite* site_ = nullptr;
  odb::dbBlock* block_ = nullptr;
};

// PlacerBaseCommon must pick up every master that takes up a placement site,
// the same set dpl works on.  Endcaps are the interesting case: they are
// neither CORE nor BLOCK, so a placer filtering on those two classes drops
// them.  In gf180 that silently hid all the PHY_EDGE_ROW_* cells (CLASS
// ENDCAP PRE) sitting at both ends of every row, while the tap cells
// (CLASS CORE WELLTAP) were picked up as usual.
class MasterTypeVisibility : public PlacerBaseTest,
                             public testing::WithParamInterface<MasterTypeCase>
{
};

TEST_P(MasterTypeVisibility, InstanceIsSeenByGpl)
{
  const MasterTypeCase& param = GetParam();

  odb::dbInst* inst = odb::dbInst::create(
      block_, makeMaster("test_cell", param.type), "u_test");
  // Placed at the left edge of the bottom row, where tapcell puts endcaps.
  inst->setLocation(kSiteWidth, kRowHeight);
  inst->setPlacementStatus(odb::dbPlacementStatus::LOCKED);

  PlaceOptions options;
  PlacerBaseVars vars(options);
  PlacerBaseCommon pbc(db_.get(), vars, &logger_);

  const char* master_class = odb::dbMasterType(param.type).getString();
  Instance* pb_inst = pbc.dbToPb(inst);
  if (param.occupies_a_site) {
    ASSERT_NE(pb_inst, nullptr)
        << "master class " << master_class
        << " takes up a placement site but gpl did not see the instance, so "
           "its area is free for gpl to place cells on";
    EXPECT_TRUE(pb_inst->isFixed())
        << "master class " << master_class
        << " is LOCKED and must be a fixed obstacle for gpl";
  } else {
    EXPECT_EQ(pb_inst, nullptr)
        << "master class " << master_class
        << " never stands in a row and must stay out of gpl";
  }
}

INSTANTIATE_TEST_SUITE_P(
    MasterTypes,
    MasterTypeVisibility,
    testing::ValuesIn(kMasterTypes),
    [](const testing::TestParamInfo<MasterTypeCase>& info) {
      return testName(info.param.type);
    });

// A master class that odb gains but nobody classifies above would silently go
// untested, so pin the table to the enum.
TEST(MasterTypeTable, ClassifiesEveryMasterType)
{
  constexpr int kLastType = odb::dbMasterType::ENDCAP_LEF58_LEFTTOPCORNER;
  ASSERT_EQ(std::size(kMasterTypes), kLastType + 1)
      << "dbMasterType gained or lost a value; classify it in kMasterTypes";

  std::set<int> classified;
  for (const MasterTypeCase& c : kMasterTypes) {
    EXPECT_TRUE(classified.insert(c.type).second)
        << odb::dbMasterType(c.type).getString() << " is listed twice";
  }
  for (int type = 0; type <= kLastType; ++type) {
    EXPECT_EQ(classified.count(type), 1u)
        << "master class "
        << odb::dbMasterType(static_cast<odb::dbMasterType::Value>(type))
               .getString()
        << " is not classified in kMasterTypes";
  }
}

using EndcapObstacles = PlacerBaseTest;

// The consequence of the filter above: an endcap at each row end is area the
// placer cannot fill.  Dropping them let gpl spread cells at the target
// density over sites that were already taken, which dpl then had to undo.
TEST_F(EndcapObstacles, EndcapsAreFixedObstaclesWithArea)
{
  odb::dbMaster* endcap = makeMaster("endcap", odb::dbMasterType::ENDCAP_PRE);
  const int right_x = kSiteWidth + kRowSites * kSiteWidth - kEndcapWidth;
  for (int row = 0; row < kRows; ++row) {
    const int y = (row + 1) * kRowHeight;
    for (const auto& [side, x] :
         {std::pair{"left", kSiteWidth}, std::pair{"right", right_x}}) {
      odb::dbInst* inst = odb::dbInst::create(
          block_,
          endcap,
          ("PHY_EDGE_ROW_" + std::to_string(row) + "_" + side).c_str());
      inst->setLocation(x, y);
      inst->setPlacementStatus(odb::dbPlacementStatus::LOCKED);
    }
  }

  PlaceOptions options;
  PlacerBaseVars vars(options);
  auto pbc = std::make_shared<PlacerBaseCommon>(db_.get(), vars, &logger_);
  PlacerBase pb(db_.get(), pbc, &logger_, /* check_density = */ false);

  EXPECT_EQ(pb.fixedInsts().size(), 2 * kRows);
  EXPECT_EQ(pb.placeInsts().size(), 1);

  int64_t fixed_area = 0;
  for (Instance* inst : pb.fixedInsts()) {
    fixed_area += inst->getArea();
  }
  const int64_t endcap_area
      = static_cast<int64_t>(2 * kRows) * kEndcapWidth * kRowHeight;
  EXPECT_EQ(fixed_area, endcap_area)
      << "endcap area must be taken out of the area gpl is free to fill";
  EXPECT_LT(fixed_area, pb.getRegionArea());
}

// The pin density adjust resizes each movable standard cell with more than
// two signal pins toward the average pin density of those cells.
class PinDensityAdjust : public PlacerBaseTest
{
 protected:
  // A master `sites` wide and `rows` tall with `pins` signal pins.
  odb::dbMaster* makePinnedMaster(const char* name,
                                  const odb::dbMasterType::Value type,
                                  const int sites,
                                  const int rows,
                                  const int pins)
  {
    odb::dbMaster* master = odb::dbMaster::create(lib_, name);
    master->setType(odb::dbMasterType(type));
    master->setWidth(sites * kSiteWidth);
    master->setHeight(rows * kRowHeight);
    master->setSite(site_);
    for (int i = 0; i < pins; ++i) {
      odb::dbMTerm::create(master,
                           ("p" + std::to_string(i)).c_str(),
                           odb::dbIoType::INPUT,
                           odb::dbSigType::SIGNAL);
    }
    master->setFrozen();
    return master;
  }

  odb::dbInst* place(odb::dbMaster* master,
                     const std::string& name,
                     const int site,
                     const int row)
  {
    odb::dbInst* inst = odb::dbInst::create(block_, master, name.c_str());
    inst->setLocation((site + 1) * kSiteWidth, (row + 1) * kRowHeight);
    inst->setPlacementStatus(odb::dbPlacementStatus::PLACED);
    return inst;
  }

  // Five movable three-pin cells along the bottom row.
  std::vector<odb::dbInst*> placeCells()
  {
    odb::dbMaster* cell
        = makePinnedMaster("cell", odb::dbMasterType::CORE, 2, 1, 3);
    constexpr int kCells = 5;
    std::vector<odb::dbInst*> cells;
    cells.reserve(kCells);
    for (int i = 0; i < kCells; ++i) {
      cells.push_back(place(cell, "u_cell" + std::to_string(i), 4 * i, 0));
    }
    return cells;
  }

  // A movable 20-site by 4-row macro with three signal pins.
  odb::dbInst* placeMacro()
  {
    odb::dbMaster* macro
        = makePinnedMaster("macro", odb::dbMasterType::BLOCK, 20, 4, 3);
    return place(macro, "u_macro", 50, 5);
  }

  // The width and height gpl gives each of `insts`.
  std::vector<std::pair<int, int>> placerSizes(
      const std::vector<odb::dbInst*>& insts)
  {
    const PlaceOptions options;
    const PlacerBaseVars vars(options);
    const PlacerBaseCommon pbc(db_.get(), vars, &logger_);
    std::vector<std::pair<int, int>> sizes;
    for (odb::dbInst* inst : insts) {
      const Instance* placed = pbc.dbToPb(inst);
      sizes.emplace_back(placed->dx(), placed->dy());
    }
    return sizes;
  }
};

// A resized macro box could overhang the core, since the core clamp holds
// the resized box.
TEST_F(PinDensityAdjust, MovableMacroKeepsItsSize)
{
  placeCells();
  odb::dbInst* macro = placeMacro();

  const std::vector<std::pair<int, int>> sizes = placerSizes({macro});

  EXPECT_EQ(sizes[0], std::pair(20 * kSiteWidth, 4 * kRowHeight));
}

// A macro has few pins for its area; counted in the average it would push
// every multi-pin cell to the growth cap.
TEST_F(PinDensityAdjust, MovableMacroLeavesCellSizesUnchanged)
{
  const std::vector<odb::dbInst*> cells = placeCells();
  const std::vector<std::pair<int, int>> alone = placerSizes(cells);

  placeMacro();

  EXPECT_EQ(placerSizes(cells), alone);
}

class RectilinearMacroTest : public PlacerBaseTest
{
 protected:
  void SetUp() override
  {
    PlacerBaseTest::SetUp();
    overlap_layer_ = odb::dbTechLayer::create(
        db_->getTech(), "OVERLAP", odb::dbTechLayerType::OVERLAP);
  }

  // L-shaped BLOCK master: `width_sites` x `height_rows` bbox with horizontal
  // bottom leg (`width_sites` x `leg_h_rows`) and vertical left leg
  // (`leg_w_sites` x `height_rows` or `height_rows - leg_h_rows`).
  odb::dbMaster* makeLBlock(const char* name,
                            const int width_sites,
                            const int height_rows,
                            const int leg_w_sites,
                            const int leg_h_rows,
                            const bool overlapping_legs = true)
  {
    odb::dbMaster* master = odb::dbMaster::create(lib_, name);
    master->setType(odb::dbMasterType::BLOCK);
    master->setWidth(width_sites * kSiteWidth);
    master->setHeight(height_rows * kRowHeight);
    master->setSymmetryX();
    master->setSymmetryY();
    master->setSymmetryR90();
    odb::dbBox::create(master,
                       overlap_layer_,
                       0,
                       0,
                       width_sites * kSiteWidth,
                       leg_h_rows * kRowHeight);
    odb::dbBox::create(master,
                       overlap_layer_,
                       0,
                       overlapping_legs ? 0 : leg_h_rows * kRowHeight,
                       leg_w_sites * kSiteWidth,
                       height_rows * kRowHeight);
    master->setFrozen();
    return master;
  }

  odb::dbTechLayer* overlap_layer_ = nullptr;
};

// Mirrors 6_gpl_fenced_region.png: a top-level (group == nullptr) fixed
// rectilinear macro overlapping a fenced region must create dummy instances
// for its OVERLAP legs in that region instead of disappearing completely.
TEST_F(RectilinearMacroTest, FencedRegionRespectsTopLevelRectilinearMacro)
{
  const odb::Rect core = block_->getCoreArea();
  odb::dbMaster* l_master = makeLBlock("L_BLOCK", 50, 8, 10, 2);
  odb::dbInst* l_inst = odb::dbInst::create(block_, l_master, "block0");
  l_inst->setLocation(core.xMin(), core.yMin());
  l_inst->setPlacementStatus(odb::dbPlacementStatus::FIRM);

  odb::dbRegion* region = odb::dbRegion::create(block_, "reg1");
  odb::dbBox::create(
      region, core.xMin(), core.yMin(), core.xMax(), core.yMax());
  odb::dbGroup* group = odb::dbGroup::create(region, "grp1");
  for (odb::dbInst* inst : block_->getInsts()) {
    if (!inst->isFixed()) {
      group->addInst(inst);
    }
  }

  const PlaceOptions options;
  const PlacerBaseVars vars(options);
  auto pbc = std::make_shared<PlacerBaseCommon>(db_.get(), vars, &logger_);
  PlacerBase pb(db_.get(), pbc, &logger_, /*check_density=*/false, group);

  const int64_t expected_l_area
      = static_cast<int64_t>(50 * 2 + 10 * 6) * kSiteWidth * kRowHeight;
  EXPECT_EQ(pb.dummyInsts().size(), 2u);
  EXPECT_EQ(pb.nonPlaceInstsArea(), expected_l_area);

  const odb::Rect notch(core.xMin() + 10 * kSiteWidth,
                        core.yMin() + 2 * kRowHeight,
                        core.xMin() + 50 * kSiteWidth,
                        core.yMin() + 8 * kRowHeight);
  for (const Instance* dummy : pb.dummyInsts()) {
    const odb::Rect dummy_box(
        dummy->lx(), dummy->ly(), dummy->ux(), dummy->uy());
    EXPECT_FALSE(dummy_box.overlaps(notch))
        << "dummy instance must not block sites inside the L-block notch";
  }
}

// Mirrors 7_gpl_outside_core_boundary.png: an OVERLAP leg ending strictly
// outside the left/bottom core edge within one site/row must not wrap negative
// division in getMinMaxIdx into a bogus dummy blocking column 0 / row 0.
TEST_F(RectilinearMacroTest,
       OverlapRectOutsideLeftCoreEdgeDoesNotBlockColumnZero)
{
  const odb::Rect core = block_->getCoreArea();
  // Vertical leg is 10 sites wide; place the L-block so the vertical leg ends
  // half a site strictly left of core.xMin() while the 50-site horizontal leg
  // enters the core by 40 sites minus half a site (snapping to 40 sites).
  block_->setDieArea(odb::Rect(-20 * kSiteWidth,
                               0,
                               (kRowSites + 2) * kSiteWidth,
                               (kRows + 2) * kRowHeight));
  odb::dbMaster* l_master
      = makeLBlock("L_BLOCK", 50, 8, 10, 2, /*overlapping_legs=*/false);
  odb::dbInst* l_inst = odb::dbInst::create(block_, l_master, "block0");
  const int x_shift = core.xMin() - 10 * kSiteWidth - kSiteWidth / 2;
  l_inst->setLocation(x_shift, core.yMin());
  l_inst->setPlacementStatus(odb::dbPlacementStatus::FIRM);

  const PlaceOptions options;
  const PlacerBaseVars vars(options);
  auto pbc = std::make_shared<PlacerBaseCommon>(db_.get(), vars, &logger_);
  PlacerBase pb(db_.get(), pbc, &logger_, /*check_density=*/false);

  // Only the horizontal leg inside the core (40 sites x 2 rows) is blocked.
  const int64_t expected_area
      = static_cast<int64_t>(40 * 2) * kSiteWidth * kRowHeight;
  EXPECT_EQ(pb.dummyInsts().size(), 1u);
  EXPECT_EQ(pb.nonPlaceInstsArea(), expected_area);

  const odb::Rect col0_above_horiz(core.xMin(),
                                   core.yMin() + 2 * kRowHeight,
                                   core.xMin() + kSiteWidth,
                                   core.yMin() + 8 * kRowHeight);
  for (const Instance* dummy : pb.dummyInsts()) {
    const odb::Rect dummy_box(
        dummy->lx(), dummy->ly(), dummy->ux(), dummy->uy());
    EXPECT_FALSE(dummy_box.overlaps(col0_above_horiz))
        << "outer vertical leg must not create a bogus dummy on core column 0";
  }
}

// Mirrors 8_gpl_fixed_overlap_double_count.png: when a non-rectilinear fixed
// instance precedes an overlapping rectilinear macro, FixedInst sites must not
// be overwritten with Blocked (which double-counted the overlap and triggered
// GPL-0301 utilization > 100%).
TEST_F(RectilinearMacroTest,
       OverlappingFixedInstanceAndRectilinearMacroAreNotDoubleCounted)
{
  const odb::Rect core = block_->getCoreArea();

  // Rectangular fixed block (50 x 3) created before L_BLOCK (50 x 8 with
  // legs 50 x 2 and 10 x 8). Union = 50*3 + 10*5 = 200 site-rows; naive sum
  // would be 150 + 160 = 310 site-rows.
  odb::dbMaster* rect_master = odb::dbMaster::create(lib_, "RECT_BASE");
  rect_master->setType(odb::dbMasterType::BLOCK);
  rect_master->setWidth(50 * kSiteWidth);
  rect_master->setHeight(3 * kRowHeight);
  rect_master->setFrozen();
  odb::dbInst* rect_inst = odb::dbInst::create(block_, rect_master, "rect0");
  rect_inst->setLocation(core.xMin(), core.yMin());
  rect_inst->setPlacementStatus(odb::dbPlacementStatus::FIRM);

  odb::dbMaster* l_master = makeLBlock("L_BLOCK", 50, 8, 10, 2);
  odb::dbInst* l_inst = odb::dbInst::create(block_, l_master, "block0");
  l_inst->setLocation(core.xMin(), core.yMin());
  l_inst->setPlacementStatus(odb::dbPlacementStatus::FIRM);

  // Fill 750 site-rows of movable cells (total core = 1000 site-rows):
  //   true utilization  = 750 / (1000 - 200) = 93.75% (OK)
  //   double-counted    = 750 / (1000 - 310) = 108.7% (GPL-0301 error)
  odb::dbMaster* std_master
      = makeMaster("filler_cell", odb::dbMasterType::CORE);
  for (int i = 0; i < 374; ++i) {
    odb::dbInst* cell = odb::dbInst::create(
        block_, std_master, ("u_fill_" + std::to_string(i)).c_str());
    cell->setLocation(core.xMin() + 60 * kSiteWidth, core.yMin());
    cell->setPlacementStatus(odb::dbPlacementStatus::PLACED);
  }

  const PlaceOptions options;
  const PlacerBaseVars vars(options);
  auto pbc = std::make_shared<PlacerBaseCommon>(db_.get(), vars, &logger_);
  std::unique_ptr<PlacerBase> pb;
  ASSERT_NO_THROW(pb = std::make_unique<PlacerBase>(
                      db_.get(), pbc, &logger_, /*check_density=*/true));

  const int64_t expected_union
      = static_cast<int64_t>(50 * 3 + 10 * 5) * kSiteWidth * kRowHeight;
  EXPECT_EQ(pb->nonPlaceInstsArea(), expected_union);
  EXPECT_EQ(pb->dummyInsts().size(), 1u);
  const Instance* dummy = pb->dummyInsts().front();
  EXPECT_EQ(dummy->ly(), core.yMin() + 3 * kRowHeight);
  EXPECT_EQ(dummy->uy(), core.yMin() + 8 * kRowHeight);
}

}  // namespace
}  // namespace gpl
