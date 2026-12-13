// LOCAL_POSITION_NED uses X north and Y east. Keep one scale for both axes.
function fitTrack(points, width, height, padding = 24) {
  let north = -Infinity, south = Infinity, east = -Infinity, west = Infinity;
  for (const { x, y } of points) {
    north = Math.max(north, x);
    south = Math.min(south, x);
    east = Math.max(east, y);
    west = Math.min(west, y);
  }
  const scale = Math.max(0, Math.min(
    (width - 2 * padding) / Math.max(1, east - west),
    (height - 2 * padding) / Math.max(1, north - south),
  ));
  return ({ x, y }) => ({
    px: width / 2 + (y - (east + west) / 2) * scale,
    py: height / 2 - (x - (north + south) / 2) * scale,
  });
}

// Carry fractional bytes between paints so playback speed is independent of FPS.
class ReplayClock {
  reset(now) {
    this.last = now;
    this.remainder = 0;
  }

  take(now, bytesPerSecond) {
    const elapsed = Math.max(0, Math.min(now - this.last, 100));
    this.last = now;
    const budget = this.remainder + elapsed * bytesPerSecond / 1000;
    this.remainder = budget % 1;
    return Math.min(4096, Math.floor(budget));
  }
}

if (typeof module !== "undefined") module.exports = { fitTrack, ReplayClock };
