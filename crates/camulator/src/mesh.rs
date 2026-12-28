//! Voxel grid -> triangles for the 3D view.
//!
//! The surface is drawn as the sides of voxels (or of blocks of them) where one
//! is material and its neighbor is not. Each such side is a square of two
//! triangles, and remembers which segment left it, to color it.

use crate::geom::SegmentId;
use crate::voxel::{block_voxel, VoxelGrid, NEVER};

#[derive(Clone, Debug, PartialEq)]
pub struct Mesh {
    pub positions: Vec<f32>,
    pub indices: Vec<u32>,
    /// Segment that made each vertex's surface, 0 for untouched stock.
    pub owners: Vec<u32>,
}

/// The stock just before segment `at`. `step` > 1 gives a coarser preview.
pub fn build(grid: &VoxelGrid, at: SegmentId, step: usize) -> Mesh {
    let blocks = Blocks { grid, at, step: step.max(1) };
    // Count first, so that the vectors are allocated once at their final size.
    let mut faces = 0;
    blocks.for_each_face(|_| faces += 1);
    let mut mesh = Mesh {
        positions: Vec::with_capacity(faces * 12),
        indices: Vec::with_capacity(faces * 6),
        owners: Vec::with_capacity(faces * 4),
    };
    blocks.for_each_face(|face| blocks.add(&mut mesh, face));
    mesh
}

/// One side of a block that is material, facing one that is not.
struct Face {
    /// The material block, counted in blocks.
    block: [usize; 3],
    /// 0, 1 or 2: the side faces along X, Y or Z.
    axis: usize,
    /// 0 faces down the axis, 1 up.
    side: usize,
    /// The segment that cut what it faces, 0 at the edge of the grid and where
    /// there never was stock.
    owner: u32,
}

/// The grid seen as blocks of `step` voxels a side.
struct Blocks<'a> {
    grid: &'a VoxelGrid,
    /// The stock is shown as it was just before this segment.
    at: SegmentId,
    step: usize,
}

impl Blocks<'_> {
    /// How many blocks there are along X, Y and Z.
    fn count(&self) -> [usize; 3] {
        // Rounded up, without overflowing for a huge step.
        self.grid.dims().map(|voxels| (voxels - 1) / self.step + 1)
    }

    /// The value of the voxel that decides what the block looks like.
    fn value(&self, block: [usize; 3]) -> u32 {
        let dims = self.grid.dims();
        let [x, y, z] = [0, 1, 2].map(|i| block_voxel(block[i], self.step, dims[i]));
        self.grid.get(x, y, z)
    }

    fn is_material(&self, value: u32) -> bool {
        value != NEVER && value >= self.at
    }

    /// The values of the blocks in slice x, z running fastest.
    fn read_slice(&self, x: usize, out: &mut [u32]) {
        let [_, ny, nz] = self.count();
        for y in 0..ny {
            for z in 0..nz {
                out[y * nz + z] = self.value([x, y, z]);
            }
        }
    }

    /// Call `visit` with every side to draw. Holds three slices along X at a
    /// time, to read each block only once.
    fn for_each_face(&self, mut visit: impl FnMut(Face)) {
        let count = self.count();
        let [nx, ny, nz] = count;
        let mut previous = vec![NEVER; ny * nz];
        let mut current = previous.clone();
        let mut next = previous.clone();
        self.read_slice(0, &mut current);

        for x in 0..nx {
            if x + 1 < nx {
                self.read_slice(x + 1, &mut next);
            }
            for y in 0..ny {
                for z in 0..nz {
                    let i = y * nz + z;
                    if !self.is_material(current[i]) {
                        continue;
                    }

                    // Each of its 6 sides, unless material is behind it.
                    let block = [x, y, z];
                    for axis in 0..3 {
                        for side in 0..2 {
                            let at_edge = block[axis] == if side == 0 { 0 } else { count[axis] - 1 };
                            let owner = if at_edge {
                                0
                            } else {
                                let value = match (axis, side) {
                                    (0, 0) => previous[i],
                                    (0, _) => next[i],
                                    (1, 0) => current[i - nz],
                                    (1, _) => current[i + nz],
                                    (_, 0) => current[i - 1],
                                    _ => current[i + 1],
                                };
                                if self.is_material(value) {
                                    continue;
                                }
                                // NEVER is 0, as is "no owner".
                                value
                            };
                            visit(Face { block, axis, side, owner });
                        }
                    }
                }
            }
            std::mem::swap(&mut previous, &mut current);
            std::mem::swap(&mut current, &mut next);
        }
    }

    /// Four vertices and two triangles, counterclockwise seen from outside.
    fn add(&self, mesh: &mut Mesh, face: Face) {
        let dims = self.grid.dims();
        let size = self.grid.size();
        // The corner of the grid, half a voxel before the first center.
        let start = self.grid.origin().map(|center| center - size / 2.0);
        // The other two axes, in the order that turns counterclockwise about
        // the face's axis.
        let (u, v) = ((face.axis + 1) % 3, (face.axis + 2) % 3);
        let first = (mesh.positions.len() / 3) as u32;
        for (du, dv) in [(0, 0), (1, 0), (1, 1), (0, 1)] {
            let mut corner = face.block;
            corner[face.axis] += face.side;
            corner[u] += du;
            corner[v] += dv;
            for i in 0..3 {
                let voxels = corner[i].saturating_mul(self.step).min(dims[i]);
                mesh.positions.push((start[i] + voxels as f64 * size) as f32);
            }
            mesh.owners.push(face.owner);
        }
        let order = if face.side == 1 { [0, 1, 2, 0, 2, 3] } else { [0, 2, 1, 0, 3, 2] };
        mesh.indices.extend(order.map(|i| first + i));
    }
}
