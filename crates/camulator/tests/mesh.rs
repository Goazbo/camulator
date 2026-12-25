use std::collections::{BTreeMap, BTreeSet};

use camulator::geom::{SegmentId, Vec3};
use camulator::mesh::{build, Mesh};
use camulator::stock::{Stock, StockShape, ZZero};
use camulator::voxel::{create, VoxelGrid, MATERIAL};

// A box of x by y by z voxels of 1 mm spans X 0..x, Y -y/2..y/2, Z -z/2..z/2.

fn grid(shape: StockShape, voxel: f64) -> Box<dyn VoxelGrid> {
    let stock = Stock { shape, z_zero: ZZero::Surface, xy_zero: [0.0, 0.0] };
    create(&stock, voxel).expect("a small grid")
}

fn boxed(x: f64, y: f64, z: f64) -> Box<dyn VoxelGrid> {
    grid(StockShape::Box { x, y, z }, 1.0)
}

fn every_voxel(grid: &dyn VoxelGrid) -> Vec<[usize; 3]> {
    let [nx, ny, nz] = grid.dims();
    (0..nx)
        .flat_map(|x| (0..ny).flat_map(move |y| (0..nz).map(move |z| [x, y, z])))
        .collect()
}

fn vertex(mesh: &Mesh, i: u32) -> Vec3 {
    let i = i as usize * 3;
    [0, 1, 2].map(|k| f64::from(mesh.positions[i + k]))
}

/// Half millimetres, exact for every corner used here.
fn key(p: Vec3) -> [i64; 3] {
    p.map(|v| (v * 2.0).round() as i64)
}

/// One face of the mesh, found by putting its two triangles together.
#[derive(Debug)]
struct Face {
    /// Center, in half millimetres.
    at: [i64; 3],
    /// Outward, from the winding: one of +-X, +-Y, +-Z.
    normal: [i64; 3],
    area: f64,
    owner: u32,
}

/// Checks the layout on the way: four vertices to a face, shared by no other
/// face, two triangles wound the same way, one owner.
#[track_caller]
fn faces(mesh: &Mesh) -> Vec<Face> {
    let vertices = mesh.positions.len() / 3;
    assert_eq!(mesh.positions.len() % 3, 0);
    assert_eq!(mesh.owners.len(), vertices, "one owner per vertex");
    assert_eq!(mesh.indices.len() % 6, 0, "two triangles per face");
    assert_eq!(mesh.indices.len() / 6 * 4, vertices, "four vertices per face");
    assert!(mesh.indices.iter().all(|&i| (i as usize) < vertices));

    // Group the triangles by the quad of vertices they use. The order of the
    // indices is left to the implementation.
    let mut triangles: Vec<[u32; 3]> =
        mesh.indices.chunks(3).map(|t| [t[0], t[1], t[2]]).collect();
    let mut used = BTreeSet::new();
    let mut faces = Vec::new();
    while let Some(first) = triangles.pop() {
        let partner = triangles
            .iter()
            .position(|t| t.iter().filter(|&i| first.contains(i)).count() == 2)
            .expect("a second triangle sharing two vertices");
        let second = triangles.swap_remove(partner);
        let corners: BTreeSet<u32> = first.iter().chain(&second).copied().collect();
        assert_eq!(corners.len(), 4);
        assert!(corners.iter().all(|&i| used.insert(i)), "a vertex shared by two faces");

        let cross = |t: [u32; 3]| {
            let [a, b, c] = t.map(|i| vertex(mesh, i));
            let (u, v) = ([0, 1, 2].map(|k| b[k] - a[k]), [0, 1, 2].map(|k| c[k] - a[k]));
            [
                u[1] * v[2] - u[2] * v[1],
                u[2] * v[0] - u[0] * v[2],
                u[0] * v[1] - u[1] * v[0],
            ]
        };
        let (n, m) = (cross(first), cross(second));
        assert_eq!(key(n), key(m), "the two triangles face different ways or differ in size");
        let length = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        let normal = n.map(|c| (c / length).round() as i64);
        assert_eq!(normal.iter().map(|c| c.abs()).sum::<i64>(), 1, "not along an axis: {n:?}");

        let mut at = [0.0; 3];
        for &i in &corners {
            for (sum, v) in at.iter_mut().zip(vertex(mesh, i)) {
                *sum += v / 4.0;
            }
        }
        let owner = mesh.owners[first[0] as usize];
        assert!(corners.iter().all(|&i| mesh.owners[i as usize] == owner), "owners differ");
        // Each cross product is twice a triangle, so one of them is the face.
        faces.push(Face { at: key(at), normal, area: length, owner });
    }
    faces
}

/// Every directed edge has as many edges running the other way, by position.
#[track_caller]
fn assert_closed(mesh: &Mesh) {
    let mut edges: BTreeMap<([i64; 3], [i64; 3]), i32> = BTreeMap::new();
    for t in mesh.indices.chunks(3) {
        for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            let (a, b) = (key(vertex(mesh, a)), key(vertex(mesh, b)));
            assert_ne!(a, b, "an edge of no length");
            if a < b {
                *edges.entry((a, b)).or_default() += 1;
            } else {
                *edges.entry((b, a)).or_default() -= 1;
            }
        }
    }
    assert!(!edges.is_empty());
    for (edge, balance) in edges {
        assert_eq!(balance, 0, "edge {edge:?} is open");
    }
}

fn corners(mesh: &Mesh) -> BTreeSet<[i64; 3]> {
    (0..mesh.positions.len() as u32 / 3).map(|i| key(vertex(mesh, i))).collect()
}

/// Every corner of the lattice with these coordinates, in mm.
fn lattice(x: &[f64], y: &[f64], z: &[f64]) -> BTreeSet<[i64; 3]> {
    x.iter()
        .flat_map(|&i| y.iter().flat_map(move |&j| z.iter().map(move |&k| key([i, j, k]))))
        .collect()
}

/// (center in mm, normal, owner) of the faces that have an owner.
fn owned(mesh: &Mesh) -> BTreeSet<([i64; 3], [i64; 3], u32)> {
    faces(mesh).iter().filter(|f| f.owner != 0).map(|f| (f.at, f.normal, f.owner)).collect()
}

const DIRECTIONS: [[i64; 3]; 6] =
    [[-1, 0, 0], [1, 0, 0], [0, -1, 0], [0, 1, 0], [0, 0, -1], [0, 0, 1]];

// faces and vertices

#[test]
fn one_voxel_gives_6_faces_24_vertices_12_triangles() {
    let mesh = build(boxed(1.0, 1.0, 1.0).as_ref(), 1, 1);
    assert_eq!(mesh.positions.len(), 24 * 3);
    assert_eq!(mesh.indices.len(), 12 * 3);
    assert_eq!(mesh.owners, vec![0; 24]);
    assert_eq!(faces(&mesh).len(), 6);
}

#[test]
fn two_adjacent_voxels_share_no_inner_face() {
    let mesh = build(boxed(2.0, 1.0, 1.0).as_ref(), 1, 1);
    let faces = faces(&mesh);
    assert_eq!(faces.len(), 10);
    assert_eq!(mesh.positions.len(), 40 * 3);
    // Nothing at x = 1 facing along X.
    assert!(faces.iter().all(|f| !(f.at[0] == 2 && f.normal[0] != 0)), "{faces:?}");
}

#[test]
fn positions_are_voxel_corners_in_stock_coordinates() {
    // One voxel of 2 mm: X 0..2, Y -1..1, Z -1..1.
    let mesh = build(grid(StockShape::Box { x: 2.0, y: 2.0, z: 2.0 }, 2.0).as_ref(), 1, 1);
    assert_eq!(corners(&mesh), lattice(&[0.0, 2.0], &[-1.0, 1.0], &[-1.0, 1.0]));
}

#[test]
fn corners_of_a_voxel_away_from_the_origin() {
    let g = boxed(3.0, 3.0, 3.0);
    for [x, y, z] in every_voxel(g.as_ref()) {
        if [x, y, z] != [2, 1, 0] {
            g.cut(x, y, z, 1);
        }
    }
    let mesh = build(g.as_ref(), MATERIAL, 1);
    assert_eq!(corners(&mesh), lattice(&[2.0, 3.0], &[-0.5, 0.5], &[-1.5, -0.5]));
}

#[test]
fn faces_are_wound_outward_in_all_six_directions() {
    // One voxel, centered at (0.5, 0, 0).
    let mesh = build(boxed(1.0, 1.0, 1.0).as_ref(), 1, 1);
    let got: BTreeSet<_> = faces(&mesh).iter().map(|f| (f.at, f.normal)).collect();
    // The face in direction d is half a voxel from the center, along d.
    let expected: BTreeSet<_> =
        DIRECTIONS.iter().map(|&d| ([1 + d[0], d[1], d[2]], d)).collect();
    assert_eq!(got, expected);
    assert!(faces(&mesh).iter().all(|f| (f.area - 1.0).abs() < 1e-6));
}

// closed surface

/// An uneven shape with steps, a hole through it and voxels that only touch
/// by an edge or a corner.
fn uneven() -> Box<dyn VoxelGrid> {
    let g = boxed(5.0, 4.0, 3.0);
    for [x, y, z] in every_voxel(g.as_ref()) {
        if (x * 7 + y * 5 + z * 3) % 4 == 0 || (x == 2 && y == 1) {
            g.cut(x, y, z, 1 + (x + y + z) as u32);
        }
    }
    g
}

#[test]
fn the_surface_is_closed() {
    let mesh = build(uneven().as_ref(), MATERIAL, 1);
    assert_closed(&mesh);
}

#[test]
fn the_surface_of_a_cylinder_is_closed() {
    let g = grid(StockShape::Cylinder { length: 5.0, diameter: 6.0 }, 1.0);
    assert_closed(&build(g.as_ref(), MATERIAL, 1));
}

#[test]
fn a_coarse_surface_with_cut_off_blocks_is_closed() {
    let g = uneven();
    for step in [2, 3] {
        assert_closed(&build(g.as_ref(), MATERIAL, step));
    }
}

// owners

#[test]
fn a_face_carries_the_segment_that_cleared_the_voxel_in_front_of_it() {
    // Voxels 0, 1, 2 along X; the middle one cleared by segment 7.
    let g = boxed(3.0, 1.0, 1.0);
    g.cut(1, 0, 0, 7);
    let mesh = build(g.as_ref(), MATERIAL, 1);
    assert_eq!(faces(&mesh).len(), 12);
    let expected = BTreeSet::from([([2, 0, 0], [1, 0, 0], 7), ([4, 0, 0], [-1, 0, 0], 7)]);
    assert_eq!(owned(&mesh), expected);
}

#[test]
fn faces_beside_different_segments_carry_different_owners() {
    let g = boxed(3.0, 1.0, 1.0);
    g.cut(0, 0, 0, 3);
    g.cut(2, 0, 0, 9);
    let expected = BTreeSet::from([([2, 0, 0], [-1, 0, 0], 3), ([4, 0, 0], [1, 0, 0], 9)]);
    assert_eq!(owned(&build(g.as_ref(), MATERIAL, 1)), expected);
}

#[test]
fn faces_beside_never_material_voxels_have_no_owner() {
    let g = grid(StockShape::Cylinder { length: 3.0, diameter: 6.0 }, 1.0);
    let mesh = build(g.as_ref(), MATERIAL, 1);
    assert!(!mesh.owners.is_empty());
    assert!(mesh.owners.iter().all(|&o| o == 0));
}

// the state at a time

/// Voxels 0, 1, 2 along X; segment 5 clears the last one.
fn end_cut() -> Box<dyn VoxelGrid> {
    let g = boxed(3.0, 1.0, 1.0);
    g.cut(2, 0, 0, 5);
    g
}

#[test]
fn a_voxel_is_still_drawn_just_before_the_segment_that_cuts_it() {
    let g = end_cut();
    for at in [1, 4, 5] {
        let mesh = build(g.as_ref(), at, 1);
        // Three voxels in a row: 3 * 4 + 2.
        assert_eq!(faces(&mesh).len(), 14, "at {at}");
        assert!(mesh.owners.iter().all(|&o| o == 0), "at {at}");
    }
}

#[test]
fn a_voxel_is_gone_after_the_segment_that_cuts_it() {
    let g = end_cut();
    for at in [6, 1000, MATERIAL] {
        let mesh = build(g.as_ref(), at, 1);
        // Two voxels: 2 * 4 + 2.
        assert_eq!(faces(&mesh).len(), 10, "at {at}");
        assert_eq!(owned(&mesh), BTreeSet::from([([4, 0, 0], [1, 0, 0], 5)]), "at {at}");
    }
}

#[test]
fn later_cuts_are_not_drawn_yet() {
    let g = boxed(3.0, 1.0, 1.0);
    g.cut(0, 0, 0, 3);
    g.cut(2, 0, 0, 9);
    let mesh = build(g.as_ref(), 4 as SegmentId, 1);
    assert_eq!(corners(&mesh), lattice(&[1.0, 2.0, 3.0], &[-0.5, 0.5], &[-0.5, 0.5]));
    assert_eq!(owned(&mesh), BTreeSet::from([([2, 0, 0], [-1, 0, 0], 3)]));
}

// step

#[test]
fn step_2_draws_blocks_of_2_voxels_a_side() {
    // 2 x 2 x 2 blocks: 4 faces on each of 6 sides, each 2 x 2 mm.
    let mesh = build(boxed(4.0, 4.0, 4.0).as_ref(), 1, 2);
    let faces = faces(&mesh);
    assert_eq!(faces.len(), 24);
    assert!(faces.iter().all(|f| (f.area - 4.0).abs() < 1e-6), "{faces:?}");
    let ends = [-2.0, 0.0, 2.0];
    let all = lattice(&[0.0, 2.0, 4.0], &ends, &ends);
    // All lattice points but the one inside.
    assert_eq!(corners(&mesh).len(), 26);
    assert!(corners(&mesh).is_subset(&all));
}

#[test]
fn a_block_takes_the_state_of_its_center_voxel() {
    let g = boxed(4.0, 4.0, 4.0);
    // Index n/2 = 1 in each direction.
    g.cut(1, 1, 1, 3);
    let mesh = build(g.as_ref(), MATERIAL, 2);
    // 7 blocks left: the 3 outer faces of the missing one give way to 3 faces
    // of its neighbors.
    assert_eq!(faces(&mesh).len(), 24);
    let owners: Vec<u32> = faces(&mesh).iter().map(|f| f.owner).filter(|&o| o != 0).collect();
    assert_eq!(owners, [3, 3, 3]);
}

#[test]
fn cuts_away_from_a_blocks_center_are_not_seen() {
    let g = boxed(4.0, 4.0, 4.0);
    for [x, y, z] in every_voxel(g.as_ref()) {
        if x % 2 == 0 || y % 2 == 0 || z % 2 == 0 {
            g.cut(x, y, z, 3);
        }
    }
    let mesh = build(g.as_ref(), MATERIAL, 2);
    assert_eq!(faces(&mesh).len(), 24);
    assert!(mesh.owners.iter().all(|&o| o == 0));
}

#[test]
fn a_cut_off_block_ends_at_the_grid_and_uses_its_last_voxel() {
    // Blocks of voxels 0..3 and 3..4 along X. The second has no index 3/2
    // = 1, so voxel 3 decides.
    let g = boxed(4.0, 1.0, 1.0);
    let mesh = build(g.as_ref(), MATERIAL, 3);
    assert_eq!(corners(&mesh), lattice(&[0.0, 3.0, 4.0], &[-0.5, 0.5], &[-0.5, 0.5]));

    g.cut(3, 0, 0, 2);
    let mesh = build(g.as_ref(), MATERIAL, 3);
    assert_eq!(corners(&mesh), lattice(&[0.0, 3.0], &[-0.5, 0.5], &[-0.5, 0.5]));
    assert_eq!(owned(&mesh), BTreeSet::from([([6, 0, 0], [1, 0, 0], 2)]));
}

#[test]
fn a_cut_off_block_that_still_has_its_center_uses_it() {
    // One block of 4 voxels with a step of 5: index 5/2 = 2 decides.
    let g = boxed(4.0, 1.0, 1.0);
    g.cut(3, 0, 0, 2);
    assert_eq!(faces(&build(g.as_ref(), MATERIAL, 5)).len(), 6);
    g.cut(2, 0, 0, 3);
    assert_empty(&build(g.as_ref(), MATERIAL, 5));
}

#[test]
fn step_0_counts_as_1() {
    let mesh = build(boxed(2.0, 1.0, 1.0).as_ref(), 1, 0);
    assert_eq!(faces(&mesh).len(), 10);
}

#[test]
fn a_step_larger_than_the_grid_gives_one_block() {
    let mesh = build(boxed(4.0, 3.0, 2.0).as_ref(), 1, 10);
    assert_eq!(faces(&mesh).len(), 6);
    assert_eq!(corners(&mesh), lattice(&[0.0, 4.0], &[-1.5, 1.5], &[-1.0, 1.0]));
}

// empty, cavity

#[track_caller]
fn assert_empty(mesh: &Mesh) {
    assert!(mesh.positions.is_empty() && mesh.indices.is_empty() && mesh.owners.is_empty());
}

#[test]
fn a_fully_removed_stock_gives_an_empty_mesh() {
    let g = boxed(3.0, 3.0, 3.0);
    for [x, y, z] in every_voxel(g.as_ref()) {
        g.cut(x, y, z, 1);
    }
    for step in [1, 2] {
        assert_empty(&build(g.as_ref(), MATERIAL, step));
    }
}

#[test]
fn a_grid_without_material_gives_an_empty_mesh() {
    // One voxel of 4 mm, its center outside the 1 mm stock.
    let g = grid(StockShape::Box { x: 1.0, y: 1.0, z: 1.0 }, 4.0);
    assert_empty(&build(g.as_ref(), 1, 1));
}

#[test]
fn an_enclosed_cavity_has_its_own_faces_looking_into_it() {
    // The middle of 3 x 3 x 3, centered at (1.5, 0, 0).
    let g = boxed(3.0, 3.0, 3.0);
    g.cut(1, 1, 1, 4);
    let mesh = build(g.as_ref(), MATERIAL, 1);
    // 54 outside and 6 inside.
    assert_eq!(faces(&mesh).len(), 60);
    // The face on side d of the cavity looks back toward its center.
    let expected: BTreeSet<_> = DIRECTIONS
        .iter()
        .map(|&d| ([3 + d[0], d[1], d[2]], d.map(|c| -c), 4))
        .collect();
    assert_eq!(owned(&mesh), expected);
    assert_closed(&mesh);
}
