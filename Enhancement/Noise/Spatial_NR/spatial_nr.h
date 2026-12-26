#ifndef ENHANCEMENT_NOISE_SPATIAL_NR_H
#define ENHANCEMENT_NOISE_SPATIAL_NR_H

typedef enum {
    SPATIAL_NR_OFF, SPATIAL_NR_LOW, SPATIAL_NR_MEDIUM, SPATIAL_NR_HIGH
} SPATIAL_NR_LEVEL;

#define SPATIAL_NR_DEFAULT SPATIAL_NR_LOW
/* Active pixels only. Sensor metadata and DMA padding never enter the filter. */
#define SPATIAL_NR_MAX_WIDTH 640U

#endif
