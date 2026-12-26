use camulator::geom::{SegmentId, Vec3};
use camulator::stock::{Stock, StockShape, ZZero};
use camulator::voxel::{
    blank, create, create_layers, dims, estimate_bytes, slabs, VoxelGrid, MATERIAL, NEVER,
};

const EPS: f64 = 1e-9;

fn stock(shape: StockShape) -> Stock {
    Stock { shape, z_zero: ZZero::Surface, xy_zero: [0.0, 0.0] }
}

fn boxed(x: f64, y: f64, z: f64) -> Stock {
    stock(StockShape::Box { x, y, z })
}

fn cylinder() -> Stock {
    stock(StockShape::Cylinder { length: 10.0, diameter: 10.0 })
}

fn grid(stock: &Stock, voxel: f64) -> Box<dyn VoxelGrid> {
    create(stock, voxel).expect("a small grid")
}

/// 10 x 6 x 4 voxels of 1 mm, all material.
fn small() -> Box<dyn VoxelGrid> {
    grid(&boxed(10.0, 6.0, 4.0), 1.0)
}

fn every_voxel(grid: &dyn VoxelGrid) -> impl Iterator<Item = [usize; 3]> {
    let [nx, ny, nz] = grid.dims();
    (0..nx).flat_map(move |x| (0..ny).flat_map(move |y| (0..nz).map(move |z| [x, y, z])))
}

#[track_caller]
fn assert_vec(got: Vec3, expected: Vec3) {
    for i in 0..3 {
        assert!((got[i] - expected[i]).abs() < EPS, "got {got:?}, expected {expected:?}");
    }
}

// layout

#[test]
fn grid_covers_the_stock_from_its_minimum_corner() {
    let g = small();
    assert_eq!(g.size(), 1.0);
    assert_eq!(g.dims(), [10, 6, 4]);
    // Minimum corner (0, -3, -2) plus half a voxel.
    assert_vec(g.origin(), [0.5, -2.5, -1.5]);
}

#[test]
fn grid_is_rounded_up_to_whole_voxels() {
    let g = grid(&boxed(10.0, 6.0, 4.0), 3.0);
    // ceil(10/3), ceil(6/3), ceil(4/3)
    assert_eq!(g.dims(), [4, 2, 2]);
    assert_vec(g.origin(), [1.5, -1.5, -0.5]);
}

#[test]
fn rounded_up_voxels_with_centers_past_the_stock_are_never_material() {
    let g = grid(&boxed(10.0, 6.0, 4.0), 3.0);
    for [x, y, z] in every_voxel(g.as_ref()) {
        // Past the stock: the last x center, 10.5 > 10, and the last z
        // center, -0.5 + 3 = 2.5 > 2.
        let expected = if x == 3 || z == 1 { NEVER } else { MATERIAL };
        assert_eq!(g.get(x, y, z), expected, "voxel {x} {y} {z}");
    }
}

#[test]
fn a_voxel_larger_than_the_stock_gives_one_voxel() {
    let g = grid(&boxed(1.0, 1.0, 1.0), 4.0);
    assert_eq!(g.dims(), [1, 1, 1]);
    // (0, -0.5, -0.5) plus 2: outside the stock.
    assert_vec(g.origin(), [2.0, 1.5, 1.5]);
    assert_eq!(g.get(0, 0, 0), NEVER);
}

#[test]
fn box_voxels_start_as_material() {
    let g = small();
    for [x, y, z] in every_voxel(g.as_ref()) {
        assert_eq!(g.get(x, y, z), MATERIAL, "voxel {x} {y} {z}");
    }
}

#[test]
fn voxels_outside_a_cylinder_start_as_never_material() {
    let g = grid(&cylinder(), 1.0);
    assert_eq!(g.dims(), [10, 10, 10]);
    assert_vec(g.origin(), [0.5, -4.5, -4.5]);
    let mut material = 0;
    for [x, y, z] in every_voxel(g.as_ref()) {
        let (cy, cz) = (-4.5 + y as f64, -4.5 + z as f64);
        let expected = if cy * cy + cz * cz <= 25.0 { MATERIAL } else { NEVER };
        assert_eq!(g.get(x, y, z), expected, "voxel {x} {y} {z}");
        material += usize::from(expected == MATERIAL);
    }
    // Per quadrant of a slice: 5 + 5 + 4 + 4 + 2 = 20; 20 * 4 * 10 slices.
    assert_eq!(material, 800);
}

// cut

#[test]
fn cut_stores_the_segment_id() {
    let g = small();
    g.cut(1, 2, 3, 7);
    assert_eq!(g.get(1, 2, 3), 7);
}

#[test]
fn cut_keeps_the_smallest_id_in_any_order() {
    let g = small();
    let orders = [[2, 5, 9], [2, 9, 5], [5, 2, 9], [5, 9, 2], [9, 2, 5], [9, 5, 2]];
    for (x, order) in orders.iter().enumerate() {
        for &id in order {
            g.cut(x, 0, 0, id);
        }
        assert_eq!(g.get(x, 0, 0), 2, "order {order:?}");
    }
}

#[test]
fn each_voxel_is_addressed_on_its_own() {
    let g = small();
    let id = |[x, y, z]: [usize; 3]| (1 + x * 100 + y * 10 + z) as u32;
    for v in every_voxel(g.as_ref()) {
        g.cut(v[0], v[1], v[2], id(v));
    }
    for v in every_voxel(g.as_ref()) {
        assert_eq!(g.get(v[0], v[1], v[2]), id(v), "voxel {v:?}");
    }
}

#[test]
fn cut_never_revives_a_never_material_voxel() {
    let g = grid(&cylinder(), 1.0);
    for id in [1, 500, MATERIAL] {
        g.cut(0, 0, 0, id);
        assert_eq!(g.get(0, 0, 0), NEVER);
    }
}

#[test]
fn threads_cutting_the_same_voxels_leave_the_smallest_id() {
    const THREADS: u32 = 8;
    let g = grid(&boxed(16.0, 16.0, 16.0), 1.0);
    let voxels: Vec<_> = every_voxel(g.as_ref()).collect();
    std::thread::scope(|scope| {
        for t in 0..THREADS {
            let (g, voxels) = (g.as_ref(), &voxels);
            scope.spawn(move || {
                for round in (0..10).rev() {
                    for (i, &[x, y, z]) in voxels.iter().enumerate() {
                        // Which thread holds the smallest id varies by voxel.
                        let rank = (t + i as u32) % THREADS;
                        g.cut(x, y, z, 1 + i as u32 + 10_000 * (rank + THREADS * round));
                    }
                }
            });
        }
    });
    for (i, &[x, y, z]) in voxels.iter().enumerate() {
        assert_eq!(g.get(x, y, z), 1 + i as u32, "voxel {x} {y} {z}");
    }
}

// present

#[test]
fn uncut_material_is_present_at_any_time() {
    let g = small();
    for at in [1, 1000, MATERIAL] {
        assert!(g.present(0, 0, 0, at), "at {at}");
    }
}

#[test]
fn cut_material_is_present_up_to_the_segment_that_cut_it() {
    let g = small();
    g.cut(0, 0, 0, 5);
    assert!(g.present(0, 0, 0, 4));
    assert!(g.present(0, 0, 0, 5), "present just before segment 5 runs");
    assert!(!g.present(0, 0, 0, 6));
}

#[test]
fn a_never_material_voxel_is_not_present() {
    let g = grid(&cylinder(), 1.0);
    for at in [1, 1000, MATERIAL] {
        assert!(!g.present(0, 0, 0, at), "at {at}");
    }
}

// Debug

#[test]
fn debug_output_is_a_short_summary() {
    // A million voxels.
    let g = grid(&boxed(100.0, 100.0, 100.0), 1.0);
    let text = format!("{g:?}");
    assert!(!text.is_empty() && text.len() < 500, "{} bytes", text.len());
    let pretty = format!("{g:#?}");
    assert!(pretty.len() < 1000, "{} bytes", pretty.len());
}

// estimate_bytes

#[test]
fn estimate_is_4_bytes_per_voxel() {
    // 10 * 6 * 4 * 4
    assert_eq!(estimate_bytes(&boxed(10.0, 6.0, 4.0), 1.0), 960);
    // 1000 * 500 * 200 * 4, without allocating anything
    assert_eq!(estimate_bytes(&boxed(100.0, 50.0, 20.0), 0.1), 400_000_000);
}

#[test]
fn estimate_counts_the_rounded_up_grid() {
    // 4 * 2 * 2 * 4
    assert_eq!(estimate_bytes(&boxed(10.0, 6.0, 4.0), 3.0), 64);
}

#[test]
fn estimate_of_a_cylinder_covers_its_bounding_box() {
    // 10 * 10 * 10 * 4
    assert_eq!(estimate_bytes(&cylinder(), 1.0), 4000);
}

#[test]
fn estimate_saturates_instead_of_overflowing() {
    // 1e7 voxels a side: 4e21 bytes, more than u64 holds.
    assert_eq!(estimate_bytes(&boxed(1e7, 1e7, 1e7), 1.0), u64::MAX);
    assert_eq!(estimate_bytes(&boxed(1e300, 1e300, 1e300), 1e-300), u64::MAX);
}

// create failures

#[test]
fn create_rejects_a_bad_voxel_size() {
    for voxel in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(create(&boxed(10.0, 6.0, 4.0), voxel).is_err(), "voxel {voxel}");
    }
}

#[test]
fn create_rejects_a_bad_stock() {
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(create(&boxed(bad, 6.0, 4.0), 1.0).is_err(), "size {bad}");
    }
}

#[test]
fn create_of_an_absurdly_large_grid_is_an_error() {
    for (side, voxel) in [(1e7, 1.0), (1e300, 1e-300), (100.0, 1e-9)] {
        assert!(create(&boxed(side, side, side), voxel).is_err(), "{side} at {voxel}");
    }
}

/// A field of /proc/meminfo, in bytes.
#[cfg(target_os = "linux")]
fn meminfo(field: &str) -> u64 {
    let text = std::fs::read_to_string("/proc/meminfo").unwrap();
    let line = text.lines().find(|l| l.starts_with(field)).unwrap();
    line.split_whitespace().nth(1).unwrap().parse::<u64>().unwrap() * 1024
}

/// A stock whose grid of 1 mm voxels needs at least `bytes`.
#[cfg(target_os = "linux")]
fn stock_needing(bytes: u64) -> Stock {
    // Each mm of length is 1000 * 1000 voxels of 4 bytes.
    boxed((bytes / 4_000_000 + 1) as f64, 1000.0, 1000.0)
}

#[cfg(target_os = "linux")]
#[test]
fn create_of_a_grid_larger_than_ram_and_swap_is_an_error() {
    let total = meminfo("MemTotal:") + meminfo("SwapTotal:");
    assert!(create(&stock_needing(total * 2), 1.0).is_err());
}

#[cfg(target_os = "linux")]
#[test]
fn create_of_a_grid_larger_than_available_memory_is_an_error() {
    // Linux may grant this much and kill the process when it is written. If
    // that happens here, make sure it is this process that gets killed.
    let _ = std::fs::write("/proc/self/oom_score_adj", "1000");
    // Halfway between available and total: more than is free, less than
    // the kernel refuses outright.
    let available = meminfo("MemAvailable:");
    let bytes = available + (meminfo("MemTotal:") - available) / 2;
    assert!(create(&stock_needing(bytes), 1.0).is_err());
}

// settled details

#[test]
fn a_whole_number_of_voxels_is_not_rounded_up_by_float_error() {
    // 2.1 / 0.7 = 3.0000000000000004 in f64
    assert_eq!(grid(&boxed(2.1, 2.1, 2.1), 0.7).dims(), [3, 3, 3]);
    assert_eq!(estimate_bytes(&boxed(2.1, 2.1, 2.1), 0.7), 108);
}

#[test]
fn estimate_for_an_unusable_voxel_size_is_the_maximum() {
    for voxel in [0.0, -1.0, f64::NAN] {
        assert_eq!(estimate_bytes(&boxed(10.0, 6.0, 4.0), voxel), u64::MAX, "voxel {voxel}");
    }
}

#[test]
#[should_panic]
fn reading_past_the_grid_panics_instead_of_wrapping() {
    // y = 6 is out of range, but would be a valid flat index.
    small().get(0, 6, 0);
}

// slabs

#[test]
fn slabs_cover_every_layer_once_and_fit_the_bytes() {
    // 100 layers of 60 x 40 voxels of 4 bytes, 9600 bytes each.
    let stock = boxed(10.0, 6.0, 4.0);
    assert_eq!(dims(&stock, 0.1).unwrap(), [100, 60, 40]);
    let thirty: Vec<_> = slabs(&stock, 0.1, 30 * 9600 + 9599).unwrap();
    assert_eq!(thirty, [0..30, 30..60, 60..90, 90..100]);
    assert_eq!(slabs(&stock, 0.1, u64::MAX).unwrap(), [0..100]);
}

#[test]
fn a_slab_has_at_least_one_layer() {
    let got = slabs(&boxed(4.0, 6.0, 4.0), 1.0, 1).unwrap();
    assert_eq!(got, [0..1, 1..2, 2..3, 3..4]);
}

#[test]
fn a_finer_voxel_than_fits_in_memory_still_has_slabs() {
    // 400 GB as one grid.
    let got = slabs(&boxed(100.0, 100.0, 100.0), 0.01, 1 << 30).unwrap();
    assert_eq!(got.len(), 10_000usize.div_ceil((1 << 30) / 400_000_000));
    assert_eq!(got.last().unwrap().end, 10_000);
}

#[test]
fn an_absurd_voxel_count_or_a_bad_value_has_no_slabs() {
    for (side, voxel) in [(1e7, 1.0), (1e300, 1e-300), (100.0, 1e-9), (10.0, 0.0), (10.0, f64::NAN)] {
        let stock = boxed(side, side, side);
        assert!(dims(&stock, voxel).is_err(), "{side} at {voxel}");
        assert!(slabs(&stock, voxel, 1 << 30).is_err(), "{side} at {voxel}");
    }
    assert!(slabs(&boxed(0.0, 1.0, 1.0), 1.0, 1 << 30).is_err());
}

#[test]
fn a_slab_has_exactly_the_voxels_and_centers_of_the_whole_grid() {
    for stock in [boxed(10.0, 6.0, 4.0), cylinder(), boxed(47.3, 1.0, 1.0)] {
        for voxel in [0.1, 0.3, 0.07, 3.0] {
            let whole = grid(&stock, voxel);
            let [nx, ny, nz] = whole.dims();
            for layers in slabs(&stock, voxel, (ny * nz * 4 * 7) as u64).unwrap() {
                let slab = create_layers(&stock, voxel, layers.clone()).unwrap();
                assert_eq!(slab.dims(), [layers.len(), ny, nz]);
                assert_eq!(slab.size(), whole.size());
                assert_eq!(slab.origin(), whole.origin());
                assert_eq!(slab.first_layer(), layers.start);
                for (x, global) in layers.clone().enumerate() {
                    assert!(global < nx);
                    // As cut computes a center, with no tolerance.
                    let center =
                        slab.origin()[0] + (slab.first_layer() + x) as f64 * slab.size();
                    assert_eq!(center, whole.origin()[0] + global as f64 * whole.size(), "{voxel}");
                    for y in 0..ny {
                        for z in 0..nz {
                            assert_eq!(slab.get(x, y, z), whole.get(global, y, z), "{global} {y} {z}");
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn a_blank_grid_is_all_material() {
    let g = blank(2.0, [3, 2, 1], [1.0, 2.0, 3.0]).unwrap();
    assert_eq!((g.size(), g.dims(), g.origin()), (2.0, [3, 2, 1], [1.0, 2.0, 3.0]));
    for [x, y, z] in every_voxel(g.as_ref()) {
        assert_eq!(g.get(x, y, z), MATERIAL);
    }
}

// runs in a column

/// A run in one of a few columns, so that the runs overlap, and a segment id.
fn random_run(state: &mut u64) -> (usize, std::ops::Range<usize>, SegmentId) {
    let mut below = |n: usize| {
        *state ^= *state << 13;
        *state ^= *state >> 7;
        *state ^= *state << 17;
        (*state % n as u64) as usize
    };
    // 50 voxels, mostly to near the top, as under a tool.
    let start = below(51);
    let end = if below(2) == 0 { 50 } else { start + below(51 - start) };
    (below(3), start..end, 1 + below(1000) as SegmentId)
}

/// The column through the middle of a cylinder starts and ends with NEVER.
fn run_grid() -> Box<dyn VoxelGrid> {
    grid(&cylinder(), 0.2)
}

fn column(grid: &dyn VoxelGrid, y: usize) -> Vec<u32> {
    (0..50).map(|z| grid.get(0, y * 12, z)).collect()
}

/// `find` in both directions against a loop over `values`.
#[track_caller]
fn check_find(grid: &dyn VoxelGrid, values: &[u32], state: &mut u64, y: usize) {
    let (_, run, at) = random_run(state);
    for downward in [false, true] {
        for unwanted in [1, 3] {
            let wanted = |z: usize| z % unwanted == 0;
            let mut expected = run.clone().filter(|&z| values[z] >= at && wanted(z));
            let expected = if downward { expected.next_back() } else { expected.next() };
            let got = grid.find(0, y * 12, run.clone(), at, downward, &mut |z| {
                assert!(values[z] >= at, "asked about {z}, which is not present");
                wanted(z)
            });
            assert_eq!(got, expected, "run {run:?} at {at}, downward {downward}");
        }
    }
}

#[test]
fn cut_run_and_find_match_a_plain_loop() {
    let grid = run_grid();
    let mut columns: Vec<Vec<u32>> = (0..3).map(|y| column(grid.as_ref(), y)).collect();
    assert!(columns[0].contains(&NEVER) && columns[2].contains(&MATERIAL));
    let mut state = 1;
    for i in 0..3000 {
        let (y, run, by) = random_run(&mut state);
        // Falling ids now and then cut again what is already cut.
        let by = by + (3000 - i) / 2;
        grid.cut_run(0, y * 12, run.clone(), by);
        columns[y][run].iter_mut().for_each(|value| *value = (*value).min(by));
        assert_eq!(column(grid.as_ref(), y), columns[y]);
        check_find(grid.as_ref(), &columns[y], &mut state, y);
    }
}

#[test]
fn runs_cut_from_several_threads_leave_the_minimum() {
    let grid = run_grid();
    let mut columns: Vec<Vec<u32>> = (0..3).map(|y| column(grid.as_ref(), y)).collect();
    let runs = |thread: u64| {
        let mut state = thread + 1;
        (0..2000u32).map(move |i| {
            let (y, run, by) = random_run(&mut state);
            (y, run, by + (2000 - i))
        })
    };
    std::thread::scope(|scope| {
        for thread in 0..4 {
            let grid = grid.as_ref();
            scope.spawn(move || {
                for (y, run, by) in runs(thread) {
                    grid.cut_run(0, y * 12, run.clone(), by);
                    grid.find(0, y * 12, 0..50, by, thread % 2 == 0, &mut |_| false);
                }
            });
        }
    });
    for (y, run, by) in (0..4).flat_map(runs) {
        columns[y][run].iter_mut().for_each(|value| *value = (*value).min(by));
    }
    let mut state = 7;
    for (y, values) in columns.iter().enumerate() {
        assert_eq!(&column(grid.as_ref(), y), values);
        for _ in 0..500 {
            check_find(grid.as_ref(), values, &mut state, y);
        }
    }
}
