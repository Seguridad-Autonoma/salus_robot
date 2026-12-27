"""Generate self-contained causal views using only observed data."""
import collections
import hashlib
import json
from pathlib import Path
import statistics
import tempfile
import sys

from metrics import analyze, samples


def save(path, text):
    with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, delete=False) as staged:
        staged.write(text)
    Path(staged.name).replace(path)


def render(folder):
    c = json.loads((folder/'case.json').read_text())
    archive = folder/'archive'
    log = (archive if (archive/'signals.jsonl').exists() else folder/'trial')/'signals.jsonl'
    if not log.exists():
        save(folder/'index.html','<meta charset="utf-8">Falta el registro de señales. Revisar full.log')
        save(folder/'result.json',json.dumps({'result':'instrumentación'}))
        return {'result':'instrumentación'}
    result=folder/'result.json'
    inputs=[log,folder/'case.json',folder/'status',folder/'params',Path(__file__),
            Path(__file__).with_name('reentry.py'),Path(__file__).with_name('metrics.py'),Path(__file__).with_name('view.html')]
    if (result.exists() and (folder/'index.html').exists() and
            all(f.exists() and f.stat().st_mtime < result.stat().st_mtime for f in inputs)):
        return json.loads(result.read_text())
    rows = list(samples(log))
    m = analyze(c, rows)
    events = []
    signals = collections.defaultdict(list)
    for t, wall, k, *v in rows:
        if k == 'event':
            code, detail, stamp = v
            events.append([round(t,3),code,detail.get('input_index',''),
                           detail.get('reason_code', detail.get('reason',''))])
        elif k == 'notice' and ('SUCCESSOR_' in v[1] or 'SLOW_REPLAN' in v[1]):
            events.append([round(t,3), v[1],'',''])
        elif k in ('adopt','trigger','trigger_error'):
            events.append([round(t,3),k,*v[:2]])
        elif k == 'plan' and v[2] == 'map':
            signals[k].append([t,v[0],v[1]])
        elif k == 'scan' and v[1]=='base_footprint' and v[2]:
            signals[k].append([t,v[0],v[2]])
        elif k in ('truth','final','/cmd_vel','/cmd_vel_safe','drive','odom','health'):
            signals[k].append([t,*v])
    m['missing']=[k for k in ('plan','scan','truth','final','/cmd_vel','/cmd_vel_safe','drive','health','odom')
                  if not signals[k]]
    m['events']=events
    m['observer_version']=next((r[3] for r in rows if r[2]=='observer_version'),None)
    m['fixture_sha']=(folder/'sha').read_text().strip()
    m['launch_sha']=(folder/'launch.sha').read_text().strip() if (folder/'launch.sha').exists() else None
    m['build_sha']=(folder/'polo.commit').read_text().strip()
    m['status']=(folder/'status').read_text().strip()
    m['environment']=(folder/'environment').read_text().strip() if (folder/'environment').exists() else None
    params=(folder/'params').read_text() if (folder/'params').exists() else ''
    m['profile_missing']=[k for k in ['experimental_adopt_successor: true',
        'experimental_successor_probe: true','experimental_keep_validated_successor: true',
        'minimum_turning_radius: 3.0','desired_linear_vel: 1.333','polo_replan: true'] if k not in params]
    m['profile_key']=hashlib.sha256((json.dumps(c,sort_keys=True)+str(m['profile_missing'])+str(m['observer_version'] if c.get('trigger') else None)).encode()).hexdigest()[:10]
    if m['profile_missing'] and m['result']=='éxito':
        m['result']='instrumentación'
    if m['result']=='éxito' and (folder/'status').read_text().strip() in ('observer_error','container_exit','start_error'):
        m['result']='instrumentación'
    if m['status']=='quick_timeout' and m['result']=='éxito':
        m['result']='inconcluso'
    save(result,json.dumps(m,ensure_ascii=False,indent=2))
    doc = Path(__file__).with_name('view.html').read_text()
    data = json.dumps([c,m,signals],ensure_ascii=False).replace('<',r'\u003c')
    save(folder/'index.html',doc.replace('DATA_HERE',data))
    return m


def main(root):
    groups=collections.defaultdict(list)
    pending=[]
    for f in sorted(root.glob('*/case.json')):
        d=f.parent
        if not (d/'status').exists() or not (d/'status').stat().st_size:
            pending.append(d.name+(' · en curso' if (d/'start.log').exists() else ' · preparado'))
            continue
        m=render(d)
        c=json.loads(f.read_text())
        key=(c['id'],c['version'],c['profile'],c['seed'],c['rtf'],(d/'polo.commit').read_text().strip(),
             (d/'polo.image').read_text().strip(),m.get('profile_key','—'))
        groups[key].append((d,m))
    page=['<!doctype html><meta charset="utf-8"><style>body{max-width:1050px;margin:4% auto;font:17px system-ui;color:#16374b}td,th{padding:9px;border-bottom:1px solid #ccd}a{color:teal}</style><h1>SALUS · Regresión de obstáculos</h1><p>Los tiempos miden desde el primer avance hasta el último dato. El enlace abre la reproducción con control temporal. La separación usa la envolvente conservadora con ruedas. No hay sensor de contacto independiente.</p>']
    page.append('<p>Al generar este informe · '+' / '.join(pending)+'</p>')
    for key, runs in groups.items():
        times=[m['duration'] for d,m in runs if 'duration' in m]
        passed=sum(m['result']=='éxito' for d,m in runs)
        page.append(f'<h2>{key[0]} · {passed}/{len(runs)} éxitos</h2><p>{key[2]} · v{key[1]} · semilla {key[3]} · {key[5][:8]} · imagen {key[6][7:15]} · verificación {key[7]}</p>')
        if runs[0][1].get('reentry'):
            page.append('<p>WP0 → WP4 · ver en cada ficha la ocupación, las propuestas y el avance.</p>')
        if len(times)>1:
            page.append(f'Mediana {statistics.median(times):.1f} s · rango {min(times):.1f}–{max(times):.1f} s')
        page.append('<table><tr><th>Intento</th><th>Resultado</th><th>ROS s</th><th>Tramo s</th><th>RTF</th><th>Margen m</th><th>Pausas s</th><th>Omisión</th><th>Ocupado → omitido (s)</th></tr>')
        for d,m in runs:
            vals=[f'<a href="{d.name}/index.html">{d.name}</a>',m['result']]
            if m.get('stop_before_passage') and not m['missing'] and not m['profile_missing']:
                vals[1] += ' · WP1 y parada verificados'
            vals.extend(f'{m[k]:.2f}' if m.get(k) is not None else '—' for k in ['duration','leg_s','rtf','envelope_gap'])
            vals.extend([', '.join(f'{b-a:.2f}' for a,b in m.get('pauses',[])) or '—',str(m.get('skipped','—'))])
            delay=m.get('occupied_to_skipped_s')
            vals.append(f'{delay:.2f}' if delay is not None else '—')
            page.append('<tr>'+''.join(f'<td>{v}</td>' for v in vals)+'</tr>')
        page.append('</table>')
    page.append('<p>El estado en vivo está en el registro de cola. Cada intento conserva su configuración, perfil, resultado y señales.</p>')
    save(root/'index.html',''.join(page))


if __name__=='__main__':
    main(Path(sys.argv[1]))
