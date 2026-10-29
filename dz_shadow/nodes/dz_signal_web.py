#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""dz_signal_web.py -- driver-facing virtual traffic light on a web page (tablet): http://<laptop>:8080

Subscribes /v2x_data (v2x_msgs/Spat_new) and shows the state of ~intersection_id / ~signal_group as a big
coloured circle (grey when no SPaT for > ~stale_s). Flask when available, else a stdlib http.server fallback.
"""
import json
import threading
import time

import rospy

from v2x_msgs.msg import Spat_new

COLOR = {'protected-Movement-Allowed': 'GREEN', 'permissive-clearance': 'YELLOW', 'stop-And-Remain': 'RED'}

PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>DZ signal</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
 html,body{margin:0;height:100%%;background:#000;color:#ccc;font-family:sans-serif;overflow:hidden}
 #wrap{display:flex;flex-direction:column;align-items:center;justify-content:center;height:100%%}
 #light{width:70vmin;height:70vmin;border-radius:50%%;background:#333;box-shadow:0 0 40px #000;transition:background .1s}
 #light.GREEN{background:#19d119;box-shadow:0 0 90px #19d119}
 #light.YELLOW{background:#ffd400;box-shadow:0 0 90px #ffd400}
 #light.RED{background:#ff2a2a;box-shadow:0 0 90px #ff2a2a}
 #light.NONE{background:#333}
 #txt{margin-top:3vmin;font-size:8vmin;letter-spacing:.1em}
 #rem{font-size:14vmin;font-weight:bold;color:#fff;height:16vmin}
 #foot{position:fixed;bottom:1vmin;right:2vmin;font-size:2.5vmin;color:#555}
</style></head><body><div id="wrap">
<div id="light" class="NONE"></div><div id="rem"></div><div id="txt">waiting for SPaT</div></div>
<div id="foot">dz_shadow iid %(iid)d sg %(sg)d</div>
<script>
async function poll(){try{const r=await fetch('/state',{cache:'no-store'});const s=await r.json();
 const l=document.getElementById('light');l.className=s.color;
 document.getElementById('txt').textContent=s.color==='NONE'?'NO SIGNAL':s.color;
 document.getElementById('rem').textContent=(s.show_remaining&&s.remaining!=null&&s.color!=='NONE')?Math.ceil(s.remaining):'';
}catch(e){document.getElementById('txt').textContent='disconnected';}}
setInterval(poll,%(poll_ms)d);poll();
</script></body></html>"""


class State(object):
    def __init__(self):
        self.lock = threading.Lock()
        self.color = 'NONE'
        self.remaining = None
        self.t = 0.0


class SignalWeb(object):
    def __init__(self):
        rospy.init_node('dz_signal_web')
        gp = rospy.get_param
        self.iid = int(gp('~intersection_id', 200))
        self.sg = int(gp('~signal_group', 1))
        self.port = int(gp('~port', 8080))
        self.host = gp('~host', '0.0.0.0')
        self.stale_s = float(gp('~stale_s', 2.0))
        self.show_remaining = bool(gp('~show_remaining', False))
        self.poll_ms = int(gp('~poll_ms', 200))
        self.state = State()
        rospy.Subscriber('/v2x_data', Spat_new, self.cb_spat, queue_size=2)
        threading.Thread(target=self.serve, daemon=True).start()
        rospy.loginfo('[dz_signal_web] http://%s:%d  (iid %d, sg %d)', self.host, self.port, self.iid, self.sg)

    def cb_spat(self, msg):
        for inter in msg.interchanges:
            if inter.id.id != self.iid:
                continue
            for st in inter.states:
                if int(st.signalGroup) != self.sg or not st.state_time_speed:
                    continue
                ev = st.state_time_speed[0]
                with self.state.lock:
                    self.state.color = COLOR.get(ev.event_state, 'RED')
                    self.state.remaining = ev.timing.minEndTime / 10.0
                    self.state.t = time.time()
                return

    def snapshot(self):
        with self.state.lock:
            stale = time.time() - self.state.t > self.stale_s
            return {'color': 'NONE' if stale else self.state.color, 'remaining': self.state.remaining,
                    'show_remaining': self.show_remaining, 'stale': stale}

    def page(self):
        return PAGE % {'iid': self.iid, 'sg': self.sg, 'poll_ms': self.poll_ms}

    def serve(self):
        try:
            from flask import Flask, Response
        except ImportError:
            rospy.logwarn('[dz_signal_web] Flask not installed (pip3 install flask) -- using http.server fallback')
            return self.serve_stdlib()
        import logging
        logging.getLogger('werkzeug').setLevel(logging.WARNING)
        app = Flask('dz_signal_web')
        page = self.page()

        @app.route('/')
        def index():
            return Response(page, mimetype='text/html')

        @app.route('/state')
        def state():
            return Response(json.dumps(self.snapshot()), mimetype='application/json')

        app.run(host=self.host, port=self.port, threaded=True, debug=False, use_reloader=False)

    def serve_stdlib(self):
        from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
        outer = self
        page = self.page().encode('utf-8')

        class H(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path.startswith('/state'):
                    body = json.dumps(outer.snapshot()).encode('utf-8'); ctype = 'application/json'
                else:
                    body = page; ctype = 'text/html'
                self.send_response(200); self.send_header('Content-Type', ctype)
                self.send_header('Content-Length', str(len(body))); self.end_headers(); self.wfile.write(body)

            def log_message(self, *a):
                pass

        ThreadingHTTPServer((self.host, self.port), H).serve_forever()


if __name__ == '__main__':
    try:
        SignalWeb()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
