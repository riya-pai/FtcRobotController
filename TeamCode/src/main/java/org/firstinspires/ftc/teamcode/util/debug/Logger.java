package org.firstinspires.ftc.teamcode.util.debug;
import android.util.Log;

/**
 * Provides basic logging support by wrapping <code>android.util.Log</code> calls
 *  to add lazy message formatting and log level threshold support.
 * Typical usage is to extend this class:
 * <pre>
 * public class MyClass extends Logger&lt;MyClass&gt; {
 *     ...
 *     // within some method
 *     verbose("String.format pattern", arg1, arg2, ...);
 *     ...
 * }
 *
 * // in a container class
 * MyClass instance = new MyClass().configureLogging("some tag", Log.VERBOSE);
 * </pre>
 * An alternative is to instantiate it directly, store it in a (member) variable
 *  and manually invoke <code>configureLogging()</code> prior to use.
 */
public class Logger {
    protected static int logLevel = 0; // log level to use

    /**
     * Configures logging to use given tag and log level
     * @param tag short tag to distinguish log messages produced by this class
     * @param level log level threshold. Logging calls with levels below this threshold will be ignored
     * @return this class instance to support method chaining
     * @see Log
     */
//    @SuppressWarnings("unchecked")
//    public Logger(String tag, int level) {
//        this.logTag = tag;
//        this.logLevel = level;
//    }

    /**
     * Logs a message using <code>Log.VERBOSE</code> level.
     * Call will be ignored if currently set log level is above <code>Log.VERBOSE</code>
     * @param format message format as used by <code>String.format()</code>
     * @param args arguments to pass to <code>String.format()</code>
     */
    public static void verbose(String tag, String format, Object... args) {
        if (logLevel > Log.VERBOSE || format==null) return;
        Log.v(tag, String.format(format, args));
    }

    /**
     * Logs a message using <code>Log.DEBUG</code> level.
     * Call will be ignored if currently set log level is above <code>Log.DEBUG</code>
     * @param format message format as used by <code>String.format()</code>
     * @param args arguments to pass to <code>String.format()</code>
     */
    public static void debug(String tag, String format, Object... args) {
        if (logLevel > Log.DEBUG || format==null) return;
        Log.d(tag, String.format(format, args));
    }

    /**
     * Logs a message using <code>Log.INFO</code> level.
     * Call will be ignored if currently set log level is above <code>Log.INFO</code>
     * @param format message format as used by <code>String.format()</code>
     * @param args arguments to pass to <code>String.format()</code>
     */
    public static void info(String tag, String format, Object... args) {
        if (logLevel > Log.INFO || format==null) return;
        Log.i(tag, String.format(format, args));
    }

    /**
     * Logs a message using <code>Log.WARN</code> level.
     * Call will be ignored if currently set log level is above <code>Log.WARN</code>
     * @param format message format as used by <code>String.format()</code>
     * @param args arguments to pass to <code>String.format()</code>
     */
    public static void warn(String tag, String format, Object... args) {
        if (logLevel > Log.WARN) return;
        Object lastArgument = args.length > 0 ? args[args.length - 1] : null;
        if (lastArgument instanceof Throwable) {
            Log.w(tag, format==null ? "" : String.format(format, args), (Throwable) lastArgument);
        } else if (format!=null) {
            Log.w(tag, String.format(format, args));
        }
    }

    /**
     * Logs a message using <code>Log.ERROR</code> level.
     * Call will be ignored if currently set log level is above <code>Log.ERROR</code>
     * @param format message format as used by <code>String.format()</code>
     * @param args arguments to pass to <code>String.format()</code>
     */
    public static void error(String tag, String format, Object... args) {
        if (logLevel > Log.ERROR) return;
        Object lastArgument = args.length > 0 ? args[args.length - 1] : null;
        if (lastArgument instanceof Throwable) {
            Log.e(tag, format==null ? "" : String.format(format, args), (Throwable) lastArgument);
        } else if (format!=null) {
            Log.e(tag, String.format(format, args));
        }
    }
}
