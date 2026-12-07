import Toybox.Activity;
import Toybox.ActivityRecording;
import Toybox.Lang;
import Toybox.Position;
import Toybox.Sensor;
import Toybox.SensorLogging;
import Toybox.WatchUi;
import Toybox.System;

class SensorManager {
    var running as Boolean = false;
    var status as String = "Ready";

    var motionCallbacks as Number = 0;
    var sampleCount as Number = 0;
    var gpsCallbacks as Number = 0;

    var accelX as String = "--";
    var accelY as String = "--";
    var accelZ as String = "--";
    var latitude as String = "--";
    var longitude as String = "--";
    var gpsStatus as String = "Waiting for GPS";

    private var _logger as SensorLogging.SensorLogger? = null;
    private var _session as ActivityRecording.Session? = null;

    function initialize() {
    }

    function start() as Void {
        if (running) {
            return;
        }

        // Retry an unfinished save before creating another session.
        if (_session != null) {
            stop();
            return;
        }

        motionCallbacks = 0;
        sampleCount = 0;
        gpsCallbacks = 0;
        accelX = "--";
        accelY = "--";
        accelZ = "--";


        // Receive batches for the debug display.
        Sensor.registerSensorDataListener(
            method(:onMotion),
            {
                :period => 1,
                :accelerometer => {
                    :enabled => true,
                    :sampleRate => 25
                }
            }
        );



        // Record acceleration through Garmin's sensor logger.
        var logger = new SensorLogging.SensorLogger({
            :accelerometer => {
                :enabled => true
            },
            :gyroscope => {
                :enabled => true
            },
            :synchronous => false
        });

        var session = ActivityRecording.createSession({
            :name => "Sensor Collection",
            :sport => Activity.SPORT_GENERIC,
            :sensorLogger => logger
        });

        _logger = logger;
        _session = session;
        var heading = Sensor.getInfo().heading;
        if (heading != null) {
            System.println("INITIAL_HEADING_RAD," + heading);
        } else {
            System.println("INITIAL_HEADING_UNAVAILABLE");
        }
        running = session.start();

        if (!running) {
            Sensor.unregisterSensorDataListener();
            Position.enableLocationEvents(
                Position.LOCATION_DISABLE, null
            );

            if (session.discard()) {
                _session = null;
                _logger = null;
            }

            status = "Start failed";
            WatchUi.requestUpdate();
            return;
        }

        status = "Collecting";
        WatchUi.requestUpdate();
    }
    function prepareGps() as Void {
    Position.enableLocationEvents(
        Position.LOCATION_CONTINUOUS,
        method(:onPosition)
    );
}
    function onMotion(data as Sensor.SensorData) as Void {
        motionCallbacks++;
        var accel = data.accelerometerData;

        if (accel != null) {
            var count = accel.x.size();
            sampleCount += count;

            if (count > 0) {
                var last = count - 1;
                accelX = accel.x[last].toString();
                accelY = accel.y[last].toString();
                accelZ = accel.z[last].toString();
            }
        }

        WatchUi.requestUpdate();
    }

    function onPosition(info as Position.Info) as Void {
        gpsCallbacks++;
        var position = info.position;

        if (position != null) {
            var coordinates = position.toDegrees();
            latitude = coordinates[0].format("%.5f");
            longitude = coordinates[1].format("%.5f");
            gpsStatus = "Position available";
        } else {
            gpsStatus = "No GPS position";
            latitude = "--";
            longitude = "--";
        }

        WatchUi.requestUpdate();
    }

    function stop() as Void {
        var session = _session;

        if (session == null) {
            return;
        }

        if (session.isRecording()) {
            if (!session.stop()) {
                status = "Stop failed";
                WatchUi.requestUpdate();
                return;
            }
        }

        if (running) {
            Sensor.unregisterSensorDataListener();
            Position.enableLocationEvents(
                Position.LOCATION_DISABLE, null
            );
        }

        running = false;

        if (session.save()) {
            status = "Saved";
            _session = null;
            _logger = null;
        } else {
            status = "Save failed - retry";
        }

        WatchUi.requestUpdate();
    }
}