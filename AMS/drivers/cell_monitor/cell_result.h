/*
 * cell_result.h
 * Author: Mahad Faisal* (2026)
 *
 * What a call of the cell monitor library returns. Only CELL_OK is zero, so an error
 * can never be read as OK, also not in an "if(result)".
 */
#ifndef CELL_RESULT_H
#define CELL_RESULT_H

typedef enum {
    CELL_OK = 0,
    CELL_ERROR = 1,       /* bad argument, no or damaged answer, wrong read-back */
    CELL_BUSY = 2,        /* somebody else has the bus, or the last step still runs */
    CELL_TIMEOUT = 3
} cell_result_t;

#endif
