package com.daveshap.tricorder.diagnostics

import android.content.Context
import android.os.Build
import android.util.Log
import java.io.File
import java.io.PrintWriter
import java.io.StringWriter
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow

data class DiagEntry(
  val timestamp: String,
  val level: String, // "INFO", "WARN", "ERROR", "CRASH"
  val tag: String,
  val message: String
)

/**
 * Captures uncaught exceptions (UI thread, GLThread, coroutines) to persistent disk storage
 * so crash traces survive app restarts, and streams live GL/ARCore/Sensor diagnostics in-app.
 */
object TricorderDiagnostics {
  private const val TAG = "TricorderDiag"
  private const val MAX_ENTRIES = 250
  private const val CRASH_FILE_NAME = "last_crash.log"

  private val lock = Any()
  private val entries = ArrayDeque<DiagEntry>(MAX_ENTRIES)

  private val _logsFlow = MutableStateFlow<List<DiagEntry>>(emptyList())
  val logsFlow: StateFlow<List<DiagEntry>> = _logsFlow.asStateFlow()

  private val _errorCount = MutableStateFlow(0)
  val errorCount: StateFlow<Int> = _errorCount.asStateFlow()

  private var crashFile: File? = null
  private var installedHandler = false

  fun init(context: Context) {
    val appCtx = context.applicationContext
    val dir = File(appCtx.filesDir, "diagnostics").apply { mkdirs() }
    val file = File(dir, CRASH_FILE_NAME)
    crashFile = file

    // Load previous crash if one occurred in an earlier run
    if (file.exists() && file.length() > 0L) {
      try {
        val previousCrash = file.readText()
        record("CRASH", "PrevSession", "Recovered crash log from previous run:\n$previousCrash")
      } catch (_: Throwable) {
      }
    }

    if (!installedHandler) {
      installedHandler = true
      val defaultHandler = Thread.getDefaultUncaughtExceptionHandler()
      Thread.setDefaultUncaughtExceptionHandler { thread, throwable ->
        try {
          val trace = formatThrowable(thread.name, throwable)
          Log.e(TAG, "UNCAUGHT CRASH on ${thread.name}:\n$trace")
          crashFile?.writeText(trace)
        } catch (_: Throwable) {
        } finally {
          defaultHandler?.uncaughtException(thread, throwable)
        }
      }
    }

    info("Startup", "Diagnostics initialized on ${Build.MODEL} (SDK ${Build.VERSION.SDK_INT})")
  }

  fun info(tag: String, msg: String) {
    Log.i("$TAG:$tag", msg)
    record("INFO", tag, msg)
  }

  fun warn(tag: String, msg: String) {
    Log.w("$TAG:$tag", msg)
    record("WARN", tag, msg)
  }

  fun error(tag: String, msg: String, throwable: Throwable? = null) {
    val full = if (throwable != null) {
      "$msg\n${stackTraceToString(throwable)}"
    } else {
      msg
    }
    Log.e("$TAG:$tag", full)
    record("ERROR", tag, full)
  }

  fun clear() {
    synchronized(lock) {
      entries.clear()
      _logsFlow.value = emptyList()
      _errorCount.value = 0
    }
    try {
      crashFile?.delete()
    } catch (_: Throwable) {
    }
  }

  fun exportAsText(): String {
    val list = synchronized(lock) { entries.toList() }
    return buildString {
      appendLine("=== TRICORDER DIAGNOSTICS (${Build.MANUFACTURER} ${Build.MODEL}, SDK ${Build.VERSION.SDK_INT}) ===")
      for (e in list) {
        appendLine("[${e.timestamp}] [${e.level}] [${e.tag}] ${e.message}")
      }
    }
  }

  private fun record(level: String, tag: String, message: String) {
    val ts = SimpleDateFormat("HH:mm:ss.SSS", Locale.US).format(Date())
    val entry = DiagEntry(ts, level, tag, message)
    synchronized(lock) {
      if (entries.size >= MAX_ENTRIES) {
        entries.removeFirst()
      }
      entries.addLast(entry)
      _logsFlow.value = entries.toList().asReversed()
      if (level == "ERROR" || level == "CRASH") {
        _errorCount.value = _errorCount.value + 1
      }
    }
  }

  private fun formatThrowable(threadName: String, t: Throwable): String {
    val ts = SimpleDateFormat("yyyy-MM-dd HH:mm:ss.SSS", Locale.US).format(Date())
    return "Time: $ts\nDevice: ${Build.MODEL} (SDK ${Build.VERSION.SDK_INT})\nThread: $threadName\n${stackTraceToString(t)}"
  }

  private fun stackTraceToString(t: Throwable): String {
    val sw = StringWriter()
    t.printStackTrace(PrintWriter(sw))
    return sw.toString()
  }
}
