import Toybox.Application;
import Toybox.Lang;
import Toybox.WatchUi;
import Toybox.Position;

class _16722FinalApp extends Application.AppBase {
    var sensors as SensorManager;

    function initialize() {
        AppBase.initialize();
        sensors = new SensorManager();
    }

    // onStart() is called on application start up
    function onStart(state as Dictionary?) as Void {
        sensors.prepareGps();
    }

    // onStop() is called when your application is exiting
    function onStop(state as Dictionary?) as Void {
        sensors.stop();
        Position.enableLocationEvents(Position.LOCATION_DISABLE, null);
    }

    // Return the initial view of your application here
    function getInitialView() as [Views] or [Views, InputDelegates] {
        return [ new _16722FinalView(), new _16722FinalDelegate() ];
    }

}

function getApp() as _16722FinalApp {
    return Application.getApp() as _16722FinalApp;
}