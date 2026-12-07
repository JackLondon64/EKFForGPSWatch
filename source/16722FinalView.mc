import Toybox.Graphics;
import Toybox.Lang;
import Toybox.WatchUi;

class _16722FinalView extends WatchUi.View {
    function initialize() {
        View.initialize();
    }

    function onUpdate(dc as Graphics.Dc) as Void {
        var sensors = getApp().sensors;
        var x = dc.getWidth() / 2;
        var y = dc.getHeight() / 2;

        dc.setColor(Graphics.COLOR_WHITE, Graphics.COLOR_BLACK);
        dc.clear();

        drawLine(dc, x, y - 160, sensors.status);
        drawLine(dc, x, y - 125,
            "Batches: " + sensors.motionCallbacks + "  Samples: " + sensors.sampleCount);
        drawLine(dc, x, y - 90, "X: " + sensors.accelX + " mg");
        drawLine(dc, x, y - 60, "Y: " + sensors.accelY + " mg");
        drawLine(dc, x, y - 30, "Z: " + sensors.accelZ + " mg");
        drawLine(dc, x, y + 10, "GPS callbacks: " + sensors.gpsCallbacks);
        drawLine(dc, x, y + 40, sensors.gpsStatus);
        drawLine(dc, x, y + 70, "Lat: " + sensors.latitude);
        drawLine(dc, x, y + 100, "Lon: " + sensors.longitude);
        drawLine(dc, x, y + 140, "START: start / stop");
    }

    private function drawLine(dc as Graphics.Dc, x as Number,
                              y as Number, text as String) as Void {
        dc.drawText(x, y, Graphics.FONT_XTINY, text,
                    Graphics.TEXT_JUSTIFY_CENTER);
    }
}
