//! Deterministic microbenchmark harness with exact heap allocation counting for
//! PDLib core (`orion_worker` packet ingest, decoders, `Signal<T>`) and `pdlib-ffi` C ABI.
//!
//! Run via:
//! `cargo test --release -p pdlib-ffi --features bench-alloc --lib perf_bench -- --nocapture`

use crate::*;
use pdlib::decode::{FieldType, PacketIngestor};
use pdlib::{Imu, Pipeline, Raze, Sensor};
use std::alloc::{GlobalAlloc, Layout, System};
use std::ffi::CString;
use std::hint::black_box;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Instant;

struct CountingAlloc;

static ALLOC_COUNT: AtomicUsize = AtomicUsize::new(0);
static ALLOC_BYTES: AtomicUsize = AtomicUsize::new(0);

// SAFETY: Delegates directly to `std::alloc::System` while counting allocations.
unsafe impl GlobalAlloc for CountingAlloc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        ALLOC_COUNT.fetch_add(1, Ordering::Relaxed);
        ALLOC_BYTES.fetch_add(layout.size(), Ordering::Relaxed);
        // SAFETY: Forwarding layout to System allocator.
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        // SAFETY: Forwarding ptr/layout to System allocator.
        unsafe { System.dealloc(ptr, layout) }
    }

    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        ALLOC_COUNT.fetch_add(1, Ordering::Relaxed);
        ALLOC_BYTES.fetch_add(layout.size(), Ordering::Relaxed);
        // SAFETY: Forwarding layout to System allocator.
        unsafe { System.alloc_zeroed(layout) }
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        ALLOC_COUNT.fetch_add(1, Ordering::Relaxed);
        ALLOC_BYTES.fetch_add(new_size, Ordering::Relaxed);
        // SAFETY: Forwarding ptr/layout/new_size to System allocator.
        unsafe { System.realloc(ptr, layout, new_size) }
    }
}

#[global_allocator]
static GLOBAL_ALLOC: CountingAlloc = CountingAlloc;

fn reset_allocs() {
    ALLOC_COUNT.store(0, Ordering::SeqCst);
    ALLOC_BYTES.store(0, Ordering::SeqCst);
}

fn read_allocs() -> (usize, usize) {
    (
        ALLOC_COUNT.load(Ordering::SeqCst),
        ALLOC_BYTES.load(Ordering::SeqCst),
    )
}

fn bench<F: FnMut()>(name: &str, warmup: usize, iters: usize, mut f: F) {
    for _ in 0..warmup {
        f();
    }
    reset_allocs();
    let t0 = Instant::now();
    for _ in 0..iters {
        f();
    }
    let elapsed = t0.elapsed();
    let (allocs, bytes) = read_allocs();
    let ns_per_op = elapsed.as_nanos() as f64 / iters as f64;
    let allocs_per_op = allocs as f64 / iters as f64;
    let bytes_per_op = bytes as f64 / iters as f64;
    println!(
        "{name:<32} {:>9.1} ns/op | {:>6.2} allocs/op | {:>8.1} B/op",
        ns_per_op, allocs_per_op, bytes_per_op
    );
}

const DETECTIONS_PAYLOAD: &[u8] = br#"{
  "active": true,
  "graph": "reef-loc",
  "timestamp_ns": 9876543210,
  "rate_hz": 120.0,
  "sequence": 42,
  "detections": [
    {"id": 7, "corners": [[100.0, 200.0], [180.0, 200.0], [180.0, 280.0], [100.0, 280.0]], "decision_margin": 52.1, "hamming": 0},
    {"id": 8, "corners": [[240.0, 210.0], [310.0, 210.0], [310.0, 280.0], [240.0, 280.0]], "decision_margin": 48.7, "hamming": 0},
    {"id": 11, "corners": [[420.0, 190.0], [490.0, 190.0], [490.0, 260.0], [420.0, 260.0]], "decision_margin": 61.3, "hamming": 0},
    {"id": 12, "corners": [[520.0, 205.0], [585.0, 205.0], [585.0, 270.0], [520.0, 270.0]], "decision_margin": 44.0, "hamming": 0}
  ],
  "poses": [
    {"id": 7, "translation": [1.5, -0.2, 0.4], "quat": [1.0, 0.0, 0.0, 0.0], "ambiguity": 0.02},
    {"id": 8, "translation": [2.1, 0.3, 0.45], "quat": [0.99, 0.0, 0.0, 0.14], "ambiguity": 0.03},
    {"id": 11, "translation": [2.8, -0.6, 0.5], "quat": [0.98, 0.0, 0.0, -0.19], "ambiguity": 0.01},
    {"id": 12, "translation": [3.4, 0.1, 0.42], "quat": [1.0, 0.0, 0.0, 0.01], "ambiguity": 0.04}
  ],
  "robot_pose": {
    "valid": true,
    "frame": "rig",
    "translation": [4.25, 2.10, 0.0],
    "quat": [0.9689, 0.0, 0.0, 0.2474],
    "ambiguity": 0.02,
    "latency_ms": 6.4,
    "inlier_tags": 4,
    "inlier_ids": [7, 8, 11, 12]
  }
}"#;

const OUTPUTS_PAYLOAD: &[u8] = br#"{
  "graph": "algae-tracker",
  "run_id": 7,
  "port": "algae_x",
  "type": "f64",
  "value": 312.5,
  "timestamp_ns": 9876543210,
  "at_ms": 1765080000000,
  "ports": {
    "algae_x": {"type": "f64", "value": 312.5, "timestamp_ns": 9876543210, "at_ms": 1765080000000},
    "algae_y": {"type": "f64", "value": 184.2, "timestamp_ns": 9876543200, "at_ms": 1765080000000},
    "algae_seen": {"type": "bool", "value": true, "timestamp_ns": 9876543200, "at_ms": 1765080000000},
    "algae_count": {"type": "i64", "value": 2, "timestamp_ns": 9876543200, "at_ms": 1765080000000}
  }
}"#;

const BOARD_FAST_PAYLOAD: &[u8] = br#"{
  "ts_ms": 123456,
  "live": true,
  "imu": {
    "quat": [0.9238795, 0.0, 0.0, 0.3826834],
    "euler": [0.0, 0.0, 45.0],
    "accel": [0.02, -0.01, 9.81],
    "gyro": [0.001, -0.002, 0.15],
    "mag": [0.000025, 0.000005, -0.000040],
    "rate_hz": 200.0
  },
  "scalars": {
    "fps": 119.8,
    "cpu_temp": 48.2,
    "bus_voltage": 12.48,
    "current_a": 1.35
  }
}"#;

#[test]
fn run_perf_benchmarks() {
    let _sim = pdlib::use_simulated();
    let rt = pdlib::runtime::global();

    let ep = "orion+tcp://172.31.209.217:9200";
    let res = "helios-raze-bench01";

    // Register realistic devices/pipelines so routing actually publishes into slots.
    let _raze = Raze::new(ep);
    let reef = Pipeline::new(ep, "reef-loc");
    let algae = Pipeline::new(ep, "algae-tracker");
    let imu = Imu::new(ep);
    let power = Sensor::new(format!("{ep}/lemnos.power"));
    let board_sensor = Sensor::new(ep);

    let mut ingestor = PacketIngestor::new();
    let mut ts = 10_000_000_000_u64;
    let float_bytes = 12.48_f64.to_le_bytes();

    // Prime all slots before read benchmarks.
    ingestor.ingest_detections(ep, res, DETECTIONS_PAYLOAD, ts, rt);
    ingestor.ingest_outputs(ep, res, OUTPUTS_PAYLOAD, ts, rt);
    ingestor.ingest_board_fast(ep, res, BOARD_FAST_PAYLOAD, ts, rt);
    ingestor.ingest_lemnos_field(
        ep,
        "lemnos.power",
        "bus_voltage",
        FieldType::Float,
        &float_bytes,
        ts,
        rt,
    );

    println!("\n=== PDLib Rust Core + Orion Worker Ingest + C ABI Microbenchmarks ===");
    println!(
        "{:<32} {:>15} | {:>16} | {:>13}",
        "Benchmark", "Latency", "Allocations", "Alloc Bytes"
    );
    println!("{}", "-".repeat(86));

    // 1. Orion worker packet ingest end-to-end
    bench("ingest_detections_4tags", 200, 10_000, || {
        ts += 1_000;
        ingestor.ingest_detections(ep, res, black_box(DETECTIONS_PAYLOAD), ts, rt);
    });
    bench("ingest_outputs_4ports", 200, 10_000, || {
        ts += 1_000;
        ingestor.ingest_outputs(ep, res, black_box(OUTPUTS_PAYLOAD), ts, rt);
    });
    bench("ingest_board_fast_imu", 200, 10_000, || {
        ts += 1_000;
        ingestor.ingest_board_fast(ep, res, black_box(BOARD_FAST_PAYLOAD), ts, rt);
    });
    bench("ingest_lemnos_float", 500, 50_000, || {
        ts += 1_000;
        ingestor.ingest_lemnos_field(
            ep,
            "lemnos.power",
            "bus_voltage",
            FieldType::Float,
            black_box(&float_bytes),
            ts,
            rt,
        );
    });

    // 2. Rust Signal read path (200+ Hz robot loop)
    let pose_sig = reef.pose();
    let algae_x_sig = algae.output("algae_x");
    let imu_sig = imu.sample();
    let volt_sig = power.scalar("bus_voltage");
    let _board_fps = board_sensor.scalar("fps");

    bench("signal_refresh_pose_idle", 1_000, 100_000, || {
        let p = pose_sig.refresh().get();
        black_box(p.pose.translation.x);
    });
    bench("signal_refresh_pose_borrow", 1_000, 100_000, || {
        let x = pose_sig
            .refresh()
            .with_require_within(std::time::Duration::from_secs(60), |p| p.pose.translation.x)
            .unwrap();
        black_box(x);
    });
    bench("signal_refresh_pose_with_get", 1_000, 100_000, || {
        let x = pose_sig
            .refresh()
            .with_get(|p| p.pose.translation.x)
            .unwrap();
        black_box(x);
    });
    bench("signal_refresh_pose_new_frame", 200, 10_000, || {
        ts += 1_000;
        ingestor.ingest_detections(ep, res, black_box(DETECTIONS_PAYLOAD), ts, rt);
        let x = pose_sig
            .refresh()
            .with_get(|p| p.pose.translation.x)
            .unwrap();
        black_box(x);
    });
    bench("signal_refresh_port_f64_idle", 1_000, 100_000, || {
        let v = algae_x_sig.refresh().as_f64();
        black_box(v);
    });
    bench("signal_refresh_imu_idle", 1_000, 100_000, || {
        let s = imu_sig.refresh().get();
        black_box(s.yaw_rad);
    });
    bench("signal_refresh_scalar_idle", 1_000, 100_000, || {
        let v = volt_sig.refresh().get();
        black_box(v);
    });

    // 3. C ABI (`pdlib-ffi`) hot path with exact allocation counting
    let c_ep = CString::new(ep).unwrap();
    let c_reef = CString::new("reef-loc").unwrap();
    let c_algae = CString::new("algae-tracker").unwrap();
    let c_port = CString::new("algae_x").unwrap();
    let c_power = CString::new(format!("{ep}/lemnos.power")).unwrap();
    let c_field = CString::new("bus_voltage").unwrap();

    // SAFETY: Valid C strings and pointers throughout benchmark scope.
    unsafe {
        let p_reef = pdlib_pipeline_new(c_ep.as_ptr(), c_reef.as_ptr());
        let p_algae = pdlib_pipeline_new(c_ep.as_ptr(), c_algae.as_ptr());
        let h_imu = pdlib_imu_new(c_ep.as_ptr());
        let h_power = pdlib_sensor_new(c_power.as_ptr());

        let mut pose_out = PdPoseEstimate::default();
        bench("ffi_pipeline_pose", 1_000, 100_000, || {
            let rc = pdlib_pipeline_pose(p_reef, &mut pose_out);
            black_box((rc, pose_out.pose.translation.x));
        });

        let mut tags_buf = [PdTagDetection::default(); 8];
        let mut tags_len = 0_usize;
        let mut tags_ts = 0_u64;
        let mut tags_st = 0_i32;
        bench("ffi_pipeline_tags_4", 1_000, 100_000, || {
            let rc = pdlib_pipeline_tags(
                p_reef,
                tags_buf.as_mut_ptr(),
                tags_buf.len(),
                &mut tags_len,
                &mut tags_ts,
                &mut tags_st,
            );
            black_box((rc, tags_len, tags_buf[0].id));
        });

        let mut meta = PdPortMeta::default();
        bench("ffi_pipeline_output_meta", 1_000, 100_000, || {
            let rc = pdlib_pipeline_output(
                p_algae,
                c_port.as_ptr(),
                &mut meta,
                std::ptr::null_mut(),
                0,
                std::ptr::null_mut(),
            );
            black_box((rc, meta.float_val));
        });

        let mut json_buf = [0_i8; 256];
        let mut json_len = 0_usize;
        bench("ffi_pipeline_output_json", 1_000, 100_000, || {
            let rc = pdlib_pipeline_output(
                p_algae,
                c_port.as_ptr(),
                &mut meta,
                json_buf.as_mut_ptr(),
                json_buf.len(),
                &mut json_len,
            );
            black_box((rc, json_len));
        });

        let mut imu_out = PdImuSample::default();
        bench("ffi_imu_sample", 1_000, 100_000, || {
            let rc = pdlib_imu_sample(h_imu, &mut imu_out);
            black_box((rc, imu_out.yaw_rad));
        });

        let mut scalar_out = PdScalarSample::default();
        bench("ffi_sensor_scalar", 1_000, 100_000, || {
            let rc = pdlib_sensor_scalar(h_power, c_field.as_ptr(), &mut scalar_out);
            black_box((rc, scalar_out.value));
        });

        let s1 = pdlib_signal_from_pipeline_pose(p_reef);
        let s2 = pdlib_signal_from_pipeline_output(p_algae, c_port.as_ptr());
        let s3 = pdlib_signal_from_imu(h_imu);
        let s4 = pdlib_signal_from_sensor_scalar(h_power, c_field.as_ptr());
        let sigs = [s1, s2, s3, s4];
        let mut statuses = [0_i32; 4];
        bench("ffi_refresh_all_4", 1_000, 100_000, || {
            let rc = pdlib_refresh_all(sigs.as_ptr(), sigs.len(), statuses.as_mut_ptr());
            black_box((rc, statuses[0]));
        });

        pdlib_signal_free(s1);
        pdlib_signal_free(s2);
        pdlib_signal_free(s3);
        pdlib_signal_free(s4);
        pdlib_sensor_free(h_power);
        pdlib_imu_free(h_imu);
        pdlib_pipeline_free(p_algae);
        pdlib_pipeline_free(p_reef);
    }
}
