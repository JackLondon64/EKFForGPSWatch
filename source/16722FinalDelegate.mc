import Toybox.Lang;
import Toybox.WatchUi;

class _16722FinalDelegate extends WatchUi.BehaviorDelegate {

    function initialize() {
        BehaviorDelegate.initialize();
    }

    function onSelect() as Boolean {
        var sensors = getApp().sensors;

        if (sensors.running) {
            sensors.stop();
        } else {
            sensors.start();
        }

        return true;
    }
}