#ifndef TERRAIN_FFI_H
#define TERRAIN_FFI_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* Separate additive C ABI v1. Terrain handles permit concurrent
 * read/submit/reset; destroy only after all callers exit. Pointer buffers must
 * be valid, aligned, writable where appropriate and non-overlapping. No
 * ownership of C arrays retained. Return: 0 success, 7 invalid input, 9 panic,
 * 10 bounded queue busy. Header.status: 0 ready, 1 waiting, 2 resynchronizing,
 * 3 stale, 4 analysis error. */
typedef struct {
  double resolution, half_extent[3], max_age, max_range;
  double cell_size, layer_gap, ground_band, max_support_slope,
      min_planar_spread;
  double robot_length, robot_width, robot_height, imu_height, safety_margin;
  double max_step, max_slope, max_roughness, layer_tolerance;
  double display_radius, analysis_period, max_input_age;
  uint64_t cpu_threads, input_capacity, max_surface_voxels, max_surface_samples;
  uint64_t max_analysis_samples, max_samples_per_column, min_points;
  uint64_t max_display_voxels, max_display_cells;
  uint32_t integrate_rays, reserved;
} TmapConfig;
typedef struct {
  double position[3];
  uint32_t rgb, reserved;
} TmapVoxel;
typedef struct {
  double position[3], normal[3], slope, roughness, clearance, step;
  /* state: 0 unknown/yellow, 1 blocked/red, 2 traversable/green.
   * reason bits: slope/roughness/step/clearance/body/manual = bits 0..5.
   * unknown bits: no support/missing support/unobserved volume = bits 0..2.
   * Absent geometric scalar values are -1, never NaN. */
  uint32_t state, reasons, unknown, reserved;
} TmapCell;
typedef struct {
  uint64_t revision, generation;
  int64_t stamp_ns;
  uint64_t source, epoch, voxel_count, cell_count, dropped_updates;
  uint32_t status, reserved;
  double compute_ms;
  uint64_t accepted_frames, clipped_voxels, clipped_cells;
  double center[3];
} TmapHeader;
uint32_t tmap_abi_version(void);
void *tmap_create(const TmapConfig *config);
void tmap_destroy(void *handle);
int32_t tmap_reset(const void *handle);
/* observations remains owned by the caller; this function clones its Rust Arc.
 * stamp_ns is the original ROS scan-end time for this batch. */
int32_t tmap_submit(const void *handle, const void *observations,
                    int64_t stamp_ns);
int32_t tmap_read(const void *handle, TmapHeader *header, TmapVoxel *voxels,
                  size_t voxel_capacity, TmapCell *cells, size_t cell_capacity);
#ifdef __cplusplus
}
#endif
#endif
