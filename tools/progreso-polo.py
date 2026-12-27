#!/usr/bin/python3
"""Ventana de solo lectura para las campañas de Polo."""
import json
import math
import os
from pathlib import Path
import sys
import time

BASE = Path(os.environ.get('SALUS_ROOT', Path.home() / 'Desktop/SALUS')) / 'artifacts/campanas-polo'


class Signals:
    def __init__(self, path):
        self.path = path
        self.offset = self.clock = 0
        self.points = set()
        self.skipped = set()
        self.blocked = None
        self.case = json.loads((path.parent.parent / 'case.json').read_text())
        self.trail = []
        self.pose = None
        self.changed = False

    def read(self):
        if not self.path.exists():
            return
        with self.path.open('rb') as stream:
            stream.seek(self.offset)
            for line in stream:
                if not line.endswith(b'\n'):
                    break
                self.offset += len(line)
                if b'"truth"' not in line and b'"event"' not in line and b'"trigger"' not in line:
                    continue
                t, _, kind, *v = json.loads(line)
                self.clock = t
                if kind == 'truth':
                    self.pose = v[:3]
                    if not self.trail or math.dist(self.trail[-1], v[:2]) >= .12:
                        self.trail.append(v[:2])
                elif kind == 'trigger':
                    self.changed = True
                if kind != 'event':
                    continue
                if v[0] == 'ROUTE_BLOCKED_NEEDS_OPERATOR':
                    self.blocked = t
                if v[0] in ('ROUTE_CHECKPOINT_REACHED', 'ROUTE_CHECKPOINT_SKIPPED'):
                    index = int(v[1]['input_index'])
                    if index > 0:
                        self.points.add(index)
                        if v[0].endswith('SKIPPED'):
                            self.skipped.add(index)


def queue_snapshot(root, queue):
    manifest, pid, total = queue
    cases = [root / name / 'case.json' for name in manifest.read_text().splitlines()]
    runs = []
    for case in cases:
        result = case.parent / 'result.json'
        if result.is_file():
            runs.append(dict(factor=None, ok=json.loads(result.read_text())['result'] == 'éxito'))
    state = 'en curso'
    if len(runs) == total:
        state = 'finalizada'
    elif not Path(f'/proc/{pid}').exists():
        state = 'interrumpida'
    return dict(runs=runs, planned=range(total), state=state), cases


def snapshot(root, previous=None, queue=None):
    main = (root / 'run.py').exists()
    if queue:
        info, cases = queue_snapshot(root, queue)
    else:
        info = json.loads((root / 'summary.json').read_text())
        pattern = 'original-*/*/*/case.json' if main else '*x/*/case.json'
        cases = list(root.glob(pattern))
    runs = info['runs']
    total = len(info['planned']) * len(info.get('profiles', ['standard']))
    retry = {(r['profile'], r['case']) for r in runs if r['factor'] == 2 and not r['ok']}
    if main or info.get('confirm'):
        total += len(retry)
    done = len(runs)
    if not main:
        done = max(done, sum((p.parent / 'result.json').is_file() for p in cases))
    state = info['state']
    closed = state != 'en curso'
    title = 'Campaña ' + state if closed else 'Preparando ensayo'
    text = 'Resultados disponibles' if closed else 'Esperando datos…'
    fraction = 1 if state == 'finalizada' else 0
    signals = None
    if cases and not closed:
        p = cases[-1] if queue else max(cases, key=lambda f: f.stat().st_mtime_ns)
        case = json.loads(p.read_text())
        folder = p.parent
        name = case['id'].replace('_', ' ').replace('wp', 'WP')
        title = name[0].upper() + name[1:] + '  ·  ' + str(case['rtf']) + '×'
        if case['rtf'] == 1 and (main or info.get('confirm')):
            title += '  ·  Repetición'
        path = folder / 'trial/signals.jsonl'
        signals = previous if previous and previous.path == path else Signals(path)
        signals.read()
        n = case['finish']
        count = len(signals.points.intersection(range(1, n+1)))
        fraction = count / n
        status = folder / 'status'
        if status.exists() and status.read_text().strip():
            text = 'Evaluando resultado'
            fraction = 1
        elif not (folder / 'start.log').exists():
            text = 'Esperando turno'
        elif not signals.offset:
            text = 'Iniciando Gazebo…'
        elif signals.blocked is not None:
            wait = min(8, max(0, signals.clock - signals.blocked))
            text = f'Bloqueo · observación {wait:.0f} de 8 s'
            fraction = wait / 8
        else:
            text = f'{count} de {n} puntos procesados'
            if signals.skipped:
                text += f' · {len(signals.skipped)} omitidos'
            text += f'  ·  {signals.clock:.0f} s sim.'
            if time.time() - path.stat().st_mtime > 10:
                text += ' · sin señal'
    passed = sum(r['ok'] for r in runs)
    caption = f'{passed} {"aprobado" if passed == 1 else "aprobados"}   ·   {len(runs)-passed} a revisar'
    if main or info.get('confirm'):
        caption += f'   ·   {len(retry)} repeticiones previstas'
    return signals, title, text, fraction, done, total, caption, closed


def map_image(s):
    """Vista cenital a escala uniforme en coordenadas del mundo de Gazebo."""
    import cairo
    w, h = 440, 218
    image = cairo.ImageSurface(cairo.FORMAT_ARGB32, w, h)
    ctx = cairo.Context(image)

    def color(code):
        ctx.set_source_rgb(*(v / 255 for v in bytes.fromhex(code)))

    def text(x, y, value, ink='d4e3ec', size=12):
        ctx.select_font_face('Sans', 0, 1)
        ctx.set_font_size(size)
        color(ink)
        ctx.move_to(x, y)
        ctx.show_text(value)

    def dot(x, y, radius, ink):
        color(ink)
        ctx.arc(x, y, radius, 0, math.tau)
        ctx.fill()

    dark, mint, blue, orange = '091823', '52e7bd', '85c4ff', 'ff9858'
    color(dark)
    ctx.paint()
    c = s.case
    route = c['route'][:c['finish']+1]
    start = c['start'][:2]
    bounds = [start, *route]
    if s.pose:
        bounds.append(s.pose[:2])
    for x,y,a,b in c['boxes']:
        bounds.extend([(x-a/2,y-b/2), (x+a/2,y+b/2)])
    xs, ys = zip(*bounds)
    scale = min((w-64)/max(1,max(xs)-min(xs)), 128/max(13,max(ys)-min(ys)))
    cx,cy = (max(xs)+min(xs))/2, (max(ys)+min(ys))/2

    def xy(x,y):
        return w/2+(x-cx)*scale, 92-(y-cy)*scale

    spacing = 5 if scale > 4 else 10
    color('152c3b')
    ctx.set_line_width(.8)
    for i in range(-20,21):
        x,y = xy((round(cx/spacing)+i)*spacing, (round(cy/spacing)+i)*spacing)
        ctx.move_to(x,0)
        ctx.line_to(x,184)
        ctx.move_to(0,y)
        ctx.line_to(w,y)
    ctx.stroke()

    def rect(box, ink, pending=False):
        x,y,a,b = box
        px,py = xy(x,y)
        a,b = max(2,a*scale), max(2,b*scale)
        ctx.rectangle(px-a/2,py-b/2,a,b)
        color(ink)
        if pending:
            ctx.set_dash([3,3])
            ctx.set_line_width(1.4)
            ctx.stroke()
            ctx.set_dash([])
        else:
            ctx.fill()

    for edge in c['edges']:
        rect(edge,'627e90')
    def line(points, ink, thickness, dash):
        for x,y in points:
            ctx.line_to(*xy(x,y))
        color(ink)
        ctx.set_line_width(thickness)
        ctx.set_dash(dash)
        ctx.stroke()
        ctx.set_dash([])

    line(route,blue,1.6,[5,4])
    trigger = c.get('trigger')
    if not (trigger == 'adopted_successor' and s.changed):
        for box in c['boxes']:
            rect(box,orange,trigger == 'x12' and not s.changed)
    if trigger == 'wp2':
        rect(c['barrier'],orange,not s.changed)
    line(s.trail,mint,2.4,[])
    for i,point in enumerate(route[1:],1):
        x,y = xy(*point)
        ink = orange if i in s.skipped else mint if i in s.points else blue
        dot(x,y,3.3,ink)
        dot(x,y,1.6,dark)
        text(x-4,y-10,str(i),ink,11)
    x,y = xy(*start)
    dot(x,y,6,mint)
    dot(x,y,3,dark)
    text(x-17,y+23,'Inicio',mint)
    x,y = xy(*route[-1])
    text(x-16,y+23,'Meta',blue)
    if s.pose:
        x,y,yaw = s.pose
        ctx.save()
        ctx.translate(*xy(x,y))
        ctx.rotate(-yaw)
        ctx.move_to(10,0)
        for a,b in [(-7,-7),(-4,0),(-7,7)]:
            ctx.line_to(a,b)
        ctx.close_path()
        color(dark)
        ctx.set_line_width(3)
        ctx.stroke_preserve()
        color('ffffff')
        ctx.fill()
        ctx.restore()
    color('112938')
    ctx.rectangle(0,184,w,34)
    ctx.fill()
    for x,ink,name in [(13,'ffffff','Rover'), (92,mint,'Recorrido'),(201,orange,'Obstáculo'),(316,blue,'Ruta')]:
        dot(x,201,4,ink)
        text(x+10,205,name,ink)
    text(382,205,f'{spacing} m', 'a6bdcc',11)
    image.flush()
    return image


def show(root, task=None):
    import gi
    gi.require_version('Gtk', '4.0')
    from gi.repository import Gtk, Gdk, GLib, Gio
    app = Gtk.Application(application_id='local.salus.polo.viewer',
                          flags=Gio.ApplicationFlags.HANDLES_COMMAND_LINE)

    def command(app, invocation):
        _, folder, *args = invocation.get_arguments()
        selected = (Path(args[0]), int(args[1]), int(args[2])) if args else None
        window = app.get_active_window() or create_window(app)
        window.watch(Path(folder), selected)
        return 0

    def create_window(app):
        window = Gtk.ApplicationWindow(application=app, title='SALUS · Polo')
        window.set_default_size(480, -1)
        style = Gtk.CssProvider()
        style.load_from_data(b"""
          window {background:#102130;color:#f3f8fa;}
          label {font:14px Sans;color:#c0cfd9;}
          .title {font:bold 21px Sans;color:white;}
          .section {font:bold 12px Sans;color:#78dfcf;letter-spacing:1px;}
          trough, progress {min-width:2px;min-height:10px;border-radius:6px;border:none;}
          trough {background:#314556;} progress {background:#48d5b1;}
          .queue progress {background:#82baff;}
          link {color:#91caff;}
        """)
        Gtk.StyleContext.add_provider_for_display(Gdk.Display.get_default(), style, 600)
        box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=9)
        for side in ('top','bottom','start','end'):
            getattr(box, 'set_margin_' + side)(20)
        window.set_child(box)

        def label(value='', css=None):
            item = Gtk.Label(label=value, xalign=0)
            if css:
                item.add_css_class(css)
            box.append(item)
            return item

        label('ENSAYO ACTUAL', 'section')
        title = label('', 'title')
        view = Gtk.Picture()
        view.set_size_request(440, 218)
        view.set_can_shrink(True)
        box.append(view)
        progress = Gtk.ProgressBar()
        box.append(progress)
        detail = label()
        label('COLA COMPLETA', 'section').set_margin_top(12)
        counter = label('', 'title')
        queue = Gtk.ProgressBar()
        queue.add_css_class('queue')
        box.append(queue)
        caption = label()
        link = Gtk.LinkButton.new_with_label('', 'Abrir informe ↗')
        box.append(link)
        signals = timer = None

        def refresh():
            nonlocal signals, timer
            try:
                signals, name, text, fraction, done, total, summary, closed = snapshot(root, signals, task)
                if signals:
                    surface = map_image(signals)
                    texture = Gdk.MemoryTexture.new(
                        surface.get_width(), surface.get_height(),
                        Gdk.MemoryFormat.B8G8R8A8_PREMULTIPLIED,
                        GLib.Bytes.new(bytes(surface.get_data())), surface.get_stride())
                    view.set_paintable(texture)
                title.set_text(name)
                detail.set_text(text)
                progress.set_fraction(fraction)
                ratio = min(1, done / max(total, 1))
                queue.set_fraction(ratio)
                counter.set_text(f'{done} de {total} ensayos    ·    {ratio:.0%}')
                caption.set_text(summary)
                if closed:
                    timer = None
                return not closed
            except (OSError, ValueError, KeyError):
                detail.set_text('Esperando actualización…')
                return True

        def watch(folder, selected):
            nonlocal root, task, signals, timer
            if timer:
                GLib.source_remove(timer)
            root, task, signals, timer = folder, selected, None, None
            view.set_paintable(None)
            title.set_text('Preparando ensayo…')
            counter.set_text('')
            caption.set_text('')
            progress.set_fraction(0)
            queue.set_fraction(0)
            link.set_uri((root / 'index.html').as_uri())
            link.set_visited(False)
            if refresh():
                timer = GLib.timeout_add_seconds(1, refresh)
            window.present()

        window.watch = watch
        return window

    app.connect('command-line', command)
    args = [str(task[0].resolve()), str(task[1]), str(task[2])] if task else []
    return app.run([sys.argv[0], str(root.resolve()), *args])


if __name__ == '__main__':
    if len(sys.argv) > 1:
        root = Path(sys.argv[1]).resolve()
    else:
        root = max((p.parent for p in BASE.glob('*/summary.json')
                    if 'planned' in json.loads(p.read_text())), key=lambda p: (p/'summary.json').stat().st_mtime)
    task = None
    if sys.argv[2:3] == ['--queue']:
        task = (Path(sys.argv[3]), int(sys.argv[4]), int(sys.argv[5]))
    sys.exit(show(root, task))
