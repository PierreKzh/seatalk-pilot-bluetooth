package fr.seatalk.pilote

import android.content.Context
import android.graphics.Canvas
import android.graphics.Paint
import android.util.AttributeSet
import android.view.View

/** Horizontal bar showing the rudder angle: centre = 0, right = starboard. */
class RudderView(ctx: Context, attrs: AttributeSet?) : View(ctx, attrs) {
    private val track = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = 0x335E6B47 }
    private val bar = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = 0xFF1E2A12.toInt() }
    private val mid = Paint().apply { color = 0xFF5E6B47.toInt(); strokeWidth = 3f }

    /** Rudder angle (degrees), or null if unknown. */
    var rudder: Int? = null
        set(v) {
            field = v
            invalidate()
        }

    private val maxDeg = 35f

    override fun onDraw(c: Canvas) {
        val w = width.toFloat()
        val h = height.toFloat()
        val r = h / 2
        c.drawRoundRect(0f, 0f, w, h, r, r, track)
        val cx = w / 2
        rudder?.let {
            val f = (it.coerceIn(-maxDeg.toInt(), maxDeg.toInt()) / maxDeg) * (w / 2)
            val left = minOf(cx, cx + f)
            val right = maxOf(cx, cx + f)
            c.drawRoundRect(left, 2f, right, h - 2f, r, r, bar)
        }
        c.drawLine(cx, 0f, cx, h, mid)
    }
}
