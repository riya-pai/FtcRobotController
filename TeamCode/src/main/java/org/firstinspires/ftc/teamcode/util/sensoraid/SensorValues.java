package org.firstinspires.ftc.teamcode.util.sensoraid;
import java.util.HashMap;
import java.util.Map;
import java.util.function.Supplier;

/** Example Usage--------------------------------------------------------------------------------------------------------------
 *         WRevColorSensor colorSensor = hardwareMap.get(WRevColorSensor.class, "color");
 *         sensorValues.addSensor(
 *                 Sensors.SensorType.COLOR,
 *                 new SensorValues.Sensor<>(() -> colorSensor.updateColorAndReturn(), 0));
 *         sensorValues.addSensor(
 *                 Sensors.SensorType.COLOR,
 *                 new SensorValues.Sensor<>(() -> {double[] rgb= colorSensor.updateColorAndReturn(); return rgb[0] > 100;}, 50));
 */
public class SensorValues {
    private final Map<Sensors.SensorType, Sensor<?>> sensorMap;

    public SensorValues() {
        sensorMap = new HashMap<>();
    }

    public <T> void addSensor(Sensors.SensorType type, Sensor<T> sensor) {
        if (sensorMap.containsKey(type)) {throw new IllegalArgumentException(String.format("Sensor: %s already exists", type.toString()));}
        sensorMap.put(type, sensor);
    }

    public void updateAll() {
        long now = System.nanoTime();
        for (Sensor<?> sensor : sensorMap.values()) {
            sensor.updateIfDue(now);
        }
//
//        //test
//        for (Sensors.SensorType type : sensorMap.keySet()) {
//            Sensor<?> sensor = sensorMap.get(type);
//            if (sensor == null) {
//                throw new IllegalArgumentException("Sensor not found: " + type);
//            }
//            if (sensor.updateIfDue(now)) {
//                Logger.info("Sensor Update: ", "%s updated at %d&n milliseconds", type.toString(), now / Sensor.NS_PER_MS);
//            }
//        }
    }

//    public void update(Sensors.SensorType ... types) {
//        long now = System.nanoTime();
//        for (Sensors.SensorType type : types) {
//            Sensor<?> sensor = sensorMap.get(type);
//            if (sensor == null) {
//                throw new IllegalArgumentException("Sensor not found: " + type);
//            }
//            sensor.updateIfDue(now);
//        }
//    }

    public boolean update(Sensors.SensorType type) {
        long now = System.nanoTime();
        Sensor<?> sensor = sensorMap.get(type);
        if (sensor == null) {
            throw new IllegalArgumentException("Sensor not found: " + type);
        }
        return sensor.updateIfDue(now);
    }

    public void forceUpdate(Sensors.SensorType type) {
        long now = System.nanoTime();
        Sensor<?> sensor = sensorMap.get(type);
        if (sensor == null) {
            throw new IllegalArgumentException("Sensor not found: " + type);
        }
        sensor.forceUpdate(now);
    }

    @SuppressWarnings("unchecked")
    public <T> T get(Sensors.SensorType type) {
        Sensor<?> sensor = sensorMap.get(type);
        if (sensor == null) {
            throw new IllegalArgumentException("Sensor not found: " + type);
        }
        return ((Sensor<T>) sensor).get();
    }

    public static class Sensor<T> {
        public static final long NS_PER_MS = 1_000_000L;
        private final Supplier<T> updater;
        private T value;
        private final long updateIntervalNs;
        private long lastUpdateTimeNs;

        public Sensor(Supplier<T> updater, long updateIntervalMs) {
            if (updater == null) throw new IllegalArgumentException("updater cannot be null");
            this.updater = updater;

            // convert milliseconds to nanoseconds
            if (updateIntervalMs > Long.MAX_VALUE / NS_PER_MS) {
                this.updateIntervalNs = Long.MAX_VALUE;
            } else {
                this.updateIntervalNs = updateIntervalMs * NS_PER_MS;
            }

            this.lastUpdateTimeNs = 0L;
            this.value = updater.get();
        }

        protected boolean updateIfDue(long nowNs) {
            if (lastUpdateTimeNs == 0L || (nowNs - lastUpdateTimeNs) >= updateIntervalNs) {
                value = updater.get();
                lastUpdateTimeNs = nowNs;
                return true;
            }
            return false;
        }

        protected void forceUpdate(long nowNs) {
            value = updater.get();
            lastUpdateTimeNs = nowNs;
        }

        protected T get() {
            return value;
        }
    }
}
