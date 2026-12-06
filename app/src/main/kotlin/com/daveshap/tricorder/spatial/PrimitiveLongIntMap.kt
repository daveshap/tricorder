package com.daveshap.tricorder.spatial

/**
 * Zero-allocation open-addressed primitive Long -> Int hash table.
 * Eliminates hundreds of thousands of boxed java.lang.Long heap allocations & GC pauses during 3D meshing.
 */
class PrimitiveLongIntMap(initialCapacityPow2: Int = 65_536) {
  companion object {
    private const val EMPTY_KEY = Long.MIN_VALUE
  }

  private var capacity = Integer.highestOneBit(initialCapacityPow2.coerceAtLeast(1024)).let {
    if (it < initialCapacityPow2) it shl 1 else it
  }
  private var mask = capacity - 1
  private var keys = LongArray(capacity) { EMPTY_KEY }
  private var values = IntArray(capacity)
  var size: Int = 0
    private set
  private var resizeThreshold = (capacity * 0.65f).toInt()

  fun clear() {
    keys.fill(EMPTY_KEY)
    size = 0
  }

  fun getOrDefault(key: Long, defaultValue: Int = -1): Int {
    if (key == EMPTY_KEY) return defaultValue
    var idx = mixHash(key) and mask
    while (true) {
      val k = keys[idx]
      if (k == EMPTY_KEY) return defaultValue
      if (k == key) return values[idx]
      idx = (idx + 1) and mask
    }
  }

  fun put(key: Long, value: Int) {
    if (key == EMPTY_KEY) return
    if (size >= resizeThreshold) {
      rehash(capacity shl 1)
    }
    var idx = mixHash(key) and mask
    while (true) {
      val k = keys[idx]
      if (k == EMPTY_KEY) {
        keys[idx] = key
        values[idx] = value
        size++
        return
      }
      if (k == key) {
        values[idx] = value
        return
      }
      idx = (idx + 1) and mask
    }
  }

  fun remove(key: Long): Boolean {
    if (key == EMPTY_KEY) return false
    var idx = mixHash(key) and mask
    while (true) {
      val k = keys[idx]
      if (k == EMPTY_KEY) return false
      if (k == key) {
        // Backward-shift deletion for linear probing
        var hole = idx
        var scan = (idx + 1) and mask
        while (true) {
          val sk = keys[scan]
          if (sk == EMPTY_KEY) {
            keys[hole] = EMPTY_KEY
            size--
            return true
          }
          val ideal = mixHash(sk) and mask
          val distHole = (hole - ideal) and mask
          val distScan = (scan - ideal) and mask
          if (distScan > distHole) {
            keys[hole] = sk
            values[hole] = values[scan]
            hole = scan
          }
          scan = (scan + 1) and mask
        }
      }
      idx = (idx + 1) and mask
    }
  }

  private fun rehash(newCap: Int) {
    val oldKeys = keys
    val oldVals = values
    capacity = newCap
    mask = capacity - 1
    keys = LongArray(capacity) { EMPTY_KEY }
    values = IntArray(capacity)
    size = 0
    resizeThreshold = (capacity * 0.65f).toInt()
    for (i in oldKeys.indices) {
      val k = oldKeys[i]
      if (k != EMPTY_KEY) {
        put(k, oldVals[i])
      }
    }
  }

  private fun mixHash(x: Long): Int {
    var z = x
    z = (z xor (z ushr 33)) * -0xae502812aa7333L
    z = (z xor (z ushr 33)) * -0x3b314601e57a13adL
    z = z xor (z ushr 33)
    return z.toInt()
  }
}
