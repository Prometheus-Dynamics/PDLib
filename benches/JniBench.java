import ca.pd.lib.*;

public final class JniBench {
    private static volatile double sink = 0.0;

    private static void bench(String name, int warmup, int iters, Runnable fn) {
        for (int i = 0; i < warmup; i++) {
            fn.run();
        }
        long t0 = System.nanoTime();
        for (int i = 0; i < iters; i++) {
            fn.run();
        }
        long dt = System.nanoTime() - t0;
        System.out.printf("%-32s %9.1f ns/op%n", name, (double) dt / iters);
    }

    public static void main(String[] args) {
        PDLib.useSimulated();
        PDLib.simInjectPose("raze-jni-bench", "reef-loc", Pose3d.fromXyzYaw(4.25, 2.10, 0.0, 0.3), 9_000_000_000L, 4, 1.8, 0.02);
        PDLib.simInjectPortJson("raze-jni-bench", "algae-tracker", "algae_x", "312.5", 9_000_000_000L);
        PDLib.simInjectImu("systemcore-jni-bench", 0.0, 0.0, 0.785, 200.0, 9_000_000_000L);
        PDLib.simInjectScalar("lemnos.power-jni-bench", "bus_voltage", 12.48, 9_000_000_000L);

        try (
            Pipeline reef = new Pipeline("raze-jni-bench", "reef-loc");
            Pipeline algae = new Pipeline("raze-jni-bench", "algae-tracker");
            Imu imu = new Imu("systemcore-jni-bench");
            Sensor power = new Sensor("lemnos.power-jni-bench")
        ) {
            PoseSignal poseSig = reef.pose();
            PortSignal portSig = algae.output("algae_x");
            ImuSignal imuSig = imu.sample();
            ScalarSignal scSig = power.scalar("bus_voltage");

            System.out.println("\n=== Java JNI Microbenchmarks (libpdlib.so) ===");
            bench("jni_pose_refresh", 10_000, 200_000, () -> sink += poseSig.refresh().get().pose.x);
            bench("jni_port_f64_refresh", 10_000, 200_000, () -> sink += portSig.refresh().asDouble(0.0));
            bench("jni_imu_refresh", 10_000, 200_000, () -> sink += imuSig.refresh().get().yawRad);
            bench("jni_scalar_refresh", 10_000, 200_000, () -> sink += scSig.refresh().get());
        }
        if (sink == -123456.789) {
            System.out.println(sink);
        }
    }
}
