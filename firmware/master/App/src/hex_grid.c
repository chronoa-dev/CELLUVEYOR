/**
 * @file hex_grid.c
 * @brief Implementation of the 10-cell hexagonal grid topology and corridor planner.
 */

#include "hex_grid.h"
#include <string.h>

/** 1-indexed lookup table of cell coordinates (index 0 is unused sentinel). */
static const HexCoord kCellCoords[CELLUVEYOR_NUM_CELLS + 1U] = {
    { -1, -1 }, /* Index 0: invalid */
    {  0,  0 }, /* Cell 1 */
    {  0,  2 }, /* Cell 2 */
    {  0,  4 }, /* Cell 3 */
    {  1,  1 }, /* Cell 4 */
    {  1,  3 }, /* Cell 5 */
    {  2,  0 }, /* Cell 6 */
    {  2,  2 }, /* Cell 7 */
    {  2,  4 }, /* Cell 8 */
    {  3,  1 }, /* Cell 9 */
    {  3,  3 }  /* Cell 10 */
};

typedef struct {
    int8_t  dx;
    int8_t  dy;
    int16_t inward_heading_deg;
} HexNeighborOffset;

/**
 * Six neighbor offsets around a target cell paired with the heading angle
 * that pushes a package FROM the neighbor back INTO the target cell.
 */
static const HexNeighborOffset kNeighborOffsets[6] = {
    { -1, -1,   60 }, /* South-West neighbor pushes North-East (+60 deg) */
    { -1,  1,  120 }, /* South-East neighbor pushes North-West (+120 deg) */
    {  0, -2,    0 }, /* West neighbor pushes East (0 deg) */
    {  0,  2,  180 }, /* East neighbor pushes West (180 deg) */
    {  1, -1,  -60 }, /* North-West neighbor pushes South-East (-60 deg) */
    {  1,  1, -120 }  /* North-East neighbor pushes South-West (-120 deg) */
};

CelluveyorStatus hex_grid_get_coord(uint8_t cell_id, HexCoord *out_coord)
{
    if (out_coord == NULL) {
        return CELLUVEYOR_ERR_NULL_PTR;
    }
    if (!celluveyor_is_valid_cell_id((int32_t)cell_id)) {
        return CELLUVEYOR_ERR_INVALID_ARG;
    }

    *out_coord = kCellCoords[cell_id];
    return CELLUVEYOR_OK;
}

uint8_t hex_grid_find_cell_id(int8_t x, int8_t y)
{
    for (uint8_t id = 1U; id <= CELLUVEYOR_NUM_CELLS; ++id) {
        if ((kCellCoords[id].x == x) && (kCellCoords[id].y == y)) {
            return id;
        }
    }
    return 0U;
}

CelluveyorStatus hex_grid_compute_heading(HexCoord from, HexCoord to, int16_t *out_heading_deg)
{
    if (out_heading_deg == NULL) {
        return CELLUVEYOR_ERR_NULL_PTR;
    }

    const int8_t dx = (int8_t)(to.x - from.x);
    const int8_t dy = (int8_t)(to.y - from.y);

    if ((dx == 0) && (dy == 2)) {
        *out_heading_deg = 0;
        return CELLUVEYOR_OK;
    }
    if ((dx == 0) && (dy == -2)) {
        *out_heading_deg = 180;
        return CELLUVEYOR_OK;
    }
    if ((dx == 1) && (dy == 1)) {
        *out_heading_deg = 60;
        return CELLUVEYOR_OK;
    }
    if ((dx == 1) && (dy == -1)) {
        *out_heading_deg = 120;
        return CELLUVEYOR_OK;
    }
    if ((dx == -1) && (dy == 1)) {
        *out_heading_deg = -60;
        return CELLUVEYOR_OK;
    }
    if ((dx == -1) && (dy == -1)) {
        *out_heading_deg = -120;
        return CELLUVEYOR_OK;
    }

    return CELLUVEYOR_ERR_INVALID_ARG;
}

static bool is_cell_in_path(uint8_t cell_id, const int8_t path[CELLUVEYOR_MAX_PATH_LEN], uint8_t len)
{
    for (uint8_t i = 0U; i < len; ++i) {
        if (path[i] == (int8_t)cell_id) {
            return true;
        }
    }
    return false;
}

CelluveyorStatus hex_grid_build_motion_plan(const int8_t path[CELLUVEYOR_MAX_PATH_LEN],
                                            int16_t cruise_velocity_rpm,
                                            int16_t approach_velocity_rpm,
                                            HexMotionPlan *out_plan)
{
    if ((path == NULL) || (out_plan == NULL)) {
        return CELLUVEYOR_ERR_NULL_PTR;
    }

    (void)memset(out_plan, 0, sizeof(*out_plan));

    /* Determine valid path length (contiguous prefix of cell IDs 1..10) */
    uint8_t len = 0U;
    for (uint8_t i = 0U; i < CELLUVEYOR_MAX_PATH_LEN; ++i) {
        if (celluveyor_is_valid_cell_id((int32_t)path[i])) {
            len++;
        } else {
            break;
        }
    }

    if (len < 2U) {
        return CELLUVEYOR_ERR_INVALID_ARG;
    }

    /* 1. Assign primary path waypoints */
    int16_t final_heading = 0;
    for (uint8_t i = 0U; i < (uint8_t)(len - 1U); ++i) {
        const uint8_t cur_id  = (uint8_t)path[i];
        const uint8_t next_id = (uint8_t)path[i + 1U];
        int16_t heading = 0;

        const CelluveyorStatus st = hex_grid_compute_heading(kCellCoords[cur_id], kCellCoords[next_id], &heading);
        if (st != CELLUVEYOR_OK) {
            return st;
        }

        out_plan->cells[cur_id].active       = true;
        out_plan->cells[cur_id].heading_deg  = heading;
        out_plan->cells[cur_id].velocity_rpm = cruise_velocity_rpm;
        final_heading = heading;
    }

    /* 2. Assign final destination cell with reduced approach velocity */
    const uint8_t dest_id = (uint8_t)path[len - 1U];
    out_plan->cells[dest_id].active       = true;
    out_plan->cells[dest_id].heading_deg  = final_heading;
    out_plan->cells[dest_id].velocity_rpm = approach_velocity_rpm;

    /* 3. Assign inward funneling vectors for non-path neighbors around waypoints [1..len-1] */
    for (uint8_t i = 1U; i < len; ++i) {
        const uint8_t wp_id = (uint8_t)path[i];
        const HexCoord wp   = kCellCoords[wp_id];

        for (uint8_t k = 0U; k < 6U; ++k) {
            const int8_t nx = (int8_t)(wp.x + kNeighborOffsets[k].dx);
            const int8_t ny = (int8_t)(wp.y + kNeighborOffsets[k].dy);
            const uint8_t neighbor_id = hex_grid_find_cell_id(nx, ny);

            if ((neighbor_id != 0U) && !is_cell_in_path(neighbor_id, path, len)) {
                out_plan->cells[neighbor_id].active       = true;
                out_plan->cells[neighbor_id].heading_deg  = kNeighborOffsets[k].inward_heading_deg;
                out_plan->cells[neighbor_id].velocity_rpm = cruise_velocity_rpm;
            }
        }
    }

    out_plan->path_length         = len;
    out_plan->destination_cell_id = dest_id;
    out_plan->destination_coord   = kCellCoords[dest_id];
    return CELLUVEYOR_OK;
}
