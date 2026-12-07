#ifndef COMM_RING_H_
#define COMM_RING_H_

/*
 * comm_ring.h
 *
 * Lock-freier Single-Producer/Single-Consumer-Bytering fuer die Kopplung
 * Vordergrund <-> ISR. Groesse muss eine Zweierpotenz sein; die Indizes
 * laufen frei (32 Bit, atomar auf Cortex-M3) und werden erst beim Zugriff
 * maskiert. Genau ein Schreiber (head) und genau ein Leser (tail).
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct
{
    uint8_t *data;
    uint32_t mask;              /* size - 1 */
    volatile uint32_t head;     /* nur Schreiber */
    volatile uint32_t tail;     /* nur Leser */
} comm_ring_t;

static inline void comm_ring_init(comm_ring_t *ring, uint8_t *storage, uint32_t size)
{
    ring->data = storage;
    ring->mask = size - 1U;
    ring->head = 0U;
    ring->tail = 0U;
}

static inline uint32_t comm_ring_used(const comm_ring_t *ring)
{
    return ring->head - ring->tail;
}

static inline uint32_t comm_ring_free(const comm_ring_t *ring)
{
    return (ring->mask + 1U) - comm_ring_used(ring);
}

/* Alles oder nichts: entweder alle length Bytes oder keines. */
static inline bool comm_ring_write(comm_ring_t *ring, const uint8_t *src, size_t length)
{
    uint32_t head = ring->head;
    size_t i;

    if ((size_t)comm_ring_free(ring) < length)
    {
        return false;
    }
    for (i = 0U; i < length; i++)
    {
        ring->data[head & ring->mask] = src[i];
        head++;
    }
    ring->head = head;   /* erst nach dem Kopieren veroeffentlichen */
    return true;
}

static inline bool comm_ring_put(comm_ring_t *ring, uint8_t byte)
{
    const uint32_t head = ring->head;

    if (comm_ring_free(ring) == 0U)
    {
        return false;
    }
    ring->data[head & ring->mask] = byte;
    ring->head = head + 1U;
    return true;
}

static inline bool comm_ring_get(comm_ring_t *ring, uint8_t *byte)
{
    const uint32_t tail = ring->tail;

    if (ring->head == tail)
    {
        return false;
    }
    *byte = ring->data[tail & ring->mask];
    ring->tail = tail + 1U;
    return true;
}

#endif /* COMM_RING_H_ */
