/**
 * @file hex_grid.h
 * @brief 10-cell hexagonal grid topology, heading solver, and funneling corridor planner.
 *
 * Double-width offset coordinate system (bottom-to-top rows):
 *   Row 3 (top):    [9]=(3,1)   [10]=(3,3)
 *   Row 2:      [6]=(2,0)  [7]=(2,2)  [8]=(2,4)
 *   Row 1:          [4]=(1,1)   [5]=(1,3)
 *   Row 0 (in): [1]=(0,0)  [2]=(0,2)  [3]=(0,4)
 */

#ifndef HEX_GRID_H
#define HEX_GRID_H

#include "celluveyor_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Logical coordinate of a hexagonal cell in double-width space. */
typedef struct {
    int8_t x;
    int8_t y;
} HexCoord;

/** Planned motion command for a single cell. */
typedef struct {
    bool    active;
    int16_t heading_deg;
    int16_t velocity_rpm;
} HexCellCommand;

/** Complete motion plan across all 10 conveyor cells for a single path execution. */
typedef struct {
    HexCellCommand cells[CELLUVEYOR_NUM_CELLS + 1U]; /**< 1-indexed by cell ID [1..10]. */
    uint8_t        path_length;
    uint8_t        destination_cell_id;
    HexCoord       destination_coord;
} HexMotionPlan;

/**
 * @brief Retrieves the logical (X, Y) coordinate for a 1-based cell ID [1..10].
 */
CelluveyorStatus hex_grid_get_coord(uint8_t cell_id, HexCoord *out_coord);

/**
 * @brief Looks up a 1-based cell ID [1..10] from logical (X, Y) coordinates.
 * @return Cell ID [1..10] if valid, or 0 if (x, y) is outside the 10-cell grid.
 */
uint8_t hex_grid_find_cell_id(int8_t x, int8_t y);

/**
 * @brief Computes the hexagonal translation heading angle [deg] between two adjacent cells.
 *
 * Heading convention:
 *   (0, +2) ->   0 deg (East)
 *   (+1,+1) ->  60 deg (North-East)
 *   (+1,-1) -> 120 deg (North-West)
 *   (0, -2) -> 180 deg (West)
 *   (-1,+1) -> -60 deg (South-East)
 *   (-1,-1) -> -120 deg (South-West)
 */
CelluveyorStatus hex_grid_compute_heading(HexCoord from, HexCoord to, int16_t *out_heading_deg);

/**
 * @brief Builds a deduplicated motion plan covering primary path cells and funneling neighbors.
 *
 * Primary path cells [0 .. len-2] drive toward the next waypoint at @p cruise_velocity_rpm.
 * The final destination cell drives along the final segment heading at @p approach_velocity_rpm.
 * Non-path neighbor cells adjacent to waypoints [1 .. len-1] drive inward to keep the package
 * centered along the corridor. Each cell is assigned at most one command (no bus duplicates).
 */
CelluveyorStatus hex_grid_build_motion_plan(const int8_t path[CELLUVEYOR_MAX_PATH_LEN],
                                            int16_t cruise_velocity_rpm,
                                            int16_t approach_velocity_rpm,
                                            HexMotionPlan *out_plan);

#ifdef __cplusplus
}
#endif

#endif /* HEX_GRID_H */
