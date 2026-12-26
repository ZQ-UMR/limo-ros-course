const $ = id => document.getElementById(id),
    NS = 'http://www.w3.org/2000/svg';
let saved = null,
    dirty = false,
    active = false,
    robot = false,
    geometry = null,
    route = [],
    poseDot = null,
    routeLayers = null;
const labels = {
    forward: '路线前向',
    backward: '路线后向（先转向）',
    left: '路线左向（先转向）',
    right: '路线右向（先转向）'
};

function message(s) {
    $('message').textContent = s
}
async function post(action, body = {}) {
    const r = await fetch('/api/' + action, {
        method: 'POST',
        headers: {
            'Content-Type': 'application/json',
            'X-Final-Control': '1'
        },
        body: JSON.stringify(body)
    });
    const d = await r.json();
    if (!r.ok) throw Error(d.error);
    return d
}

function change() {
    dirty = true;
    $('dirty').textContent = '未保存';
    buttons()
}

function buttons() {
    for (let id of ['check', 'startPrefix', 'startFull', 'stop']) $(id).disabled = !robot;
    for (let id of ['save', 'importButton', 'applySpeed', 'geometry', 'entrySpeed', 'exitHold', 'resetCorners', 'cornerSpeed', 'straightTrim']) $(id).disabled = active;
    document.querySelectorAll('#rows input,#rows select').forEach(n => n.disabled = active);
    $('startPrefix').disabled = !robot || active || dirty || !$('startConfirm').checked;
    $('startFull').disabled = !robot || active || dirty || !$('startConfirm').checked;
    $('check').disabled = !robot || active;
}

function renderEditor(cfg) {
    saved = cfg;
    $('entrySpeed').value = cfg.entry_speed_mps ?? .19;
    $('exitHold').value = cfg.exit_hold_s ?? .20;
    route = cfg.waypoints;
    $('straightTrim').value = cfg.straight_trim_deg ?? 0;
    $('cornerSpeed').value = cfg.corner_speed_mps ?? .10;
    $('count').max = cfg.segments.length;
    $('startFull').textContent = '手动启动全部 ' + cfg.segments.length + ' 段';
    $('geometry').checked = cfg.geometry_confirmed;
    $('rows').textContent = '';
    cfg.segments.forEach((l, i) => {
        const tr = document.createElement('tr');
        tr.dataset.index = i;
        tr.className = l.source === 'connector_unmeasured' ? 'pending' : '';
        const fields = [String(i + 1), l.from + ' → ' + l.to];
        fields.forEach(t => {
            const td = document.createElement('td');
            td.textContent = t;
            tr.append(td)
        });
        let td = document.createElement('td'),
            sel = document.createElement('select');
        sel.className = 'direction';
        sel.append(new Option('待选择', ''));
        Object.entries(labels).forEach(([k, v]) => sel.append(new Option(v, k)));
        sel.value = l.direction || '';
        td.append(sel);
        tr.append(td);
        for (const [cls, val, min, max, step] of [
                ['distance', l.distance_m, .031, 6, .001],
                ['speed', l.speed_mps, .02, 1, .01]
            ]) {
            td = document.createElement('td');
            const input = document.createElement('input');
            input.type = 'number';
            input.className = cls;
            input.min = min;
            input.max = max;
            input.step = step;
            input.value = val === null ? '' : val;
            input.setAttribute('aria-label', '第' + (i + 1) + '段' + cls);
            td.append(input);
            tr.append(td)
        }
        td = document.createElement('td');
        const check = document.createElement('input');
        check.type = 'checkbox';
        check.className = 'confirmed';
        check.checked = l.confirmed;
        td.append(check);
        tr.append(td);
        td = document.createElement('td');
        td.textContent = l.target_nearby ? '经过红锥桶附近（现场确认）' : l.source === 'connector_unmeasured' ? '通道待测' : '地图估算，需校准';
        tr.append(td);
        tr.querySelectorAll('input,select').forEach(n => n.oninput = change);
        $('rows').append(tr)
    });
    dirty = false;
    $('dirty').textContent = '已保存';
    drawRoute();
    buttons()
}

function collect() {
    let p = JSON.parse(JSON.stringify(saved));
    for (const id of ['entrySpeed', 'exitHold'])
        if (!$(id).reportValidity()) throw Error('请检查弯道衔接参数');
    p.entry_speed_mps = $('entrySpeed').valueAsNumber;
    p.exit_hold_s = $('exitHold').valueAsNumber;
    p.geometry_confirmed = $('geometry').checked;
    p.corner_speed_mps = Number($('cornerSpeed').value);
    p.straight_trim_deg = Number($('straightTrim').value);
    document.querySelectorAll('#rows tr').forEach((tr, i) => {
        let d = tr.querySelector('.distance').value;
        p.segments[i].direction = tr.querySelector('.direction').value || null;
        p.segments[i].distance_m = d === '' ? null : Number(d);
        p.segments[i].speed_mps = Number(tr.querySelector('.speed').value);
        p.segments[i].confirmed = tr.querySelector('.confirmed').checked
    });
    return p
}

function point(id) {
    const n = $('map').querySelector('[data-id="' + id + '"]');
    if (!n) return null;
    let x = Number(n.dataset.displayX),
        y = Number(n.dataset.displayY);
    return Number.isFinite(x) && Number.isFinite(y) ? [x, y] : null
}

function node(tag, attrs) {
    let n = document.createElementNS(NS, tag);
    Object.entries(attrs).forEach(([k, v]) => n.setAttribute(k, v));
    routeLayers.append(n);
    return n
}

function drawRoute() {
    if (!route.length || !$('map').querySelector('svg')) return;
    $('map').querySelectorAll('.node').forEach(n => n.style.display = route.includes(n.dataset.id) ? '' : 'none');
    if (routeLayers) routeLayers.remove();
    routeLayers = document.createElementNS(NS, 'g');
    $('map svg').append(routeLayers);
    const pts = route.map(point).filter(Boolean);
    node('polyline', {
        points: pts.map(p => p.join(',')).join(' '),
        fill: 'none',
        stroke: '#21a7d0',
        'stroke-width': 7,
        'stroke-linejoin': 'round',
        opacity: .65,
        'pointer-events': 'none'
    });
    poseDot = node('circle', {
        cx: pts[0][0],
        cy: pts[0][1],
        r: 11,
        fill: '#ee883a',
        stroke: 'white',
        'stroke-width': 3,
        'pointer-events': 'none'
    });
}

function renderPose(t) {
    let p = t.event === 'finished' ? t.result?.last_sample : t;
    if (!p || !p.segment || !saved || !poseDot) return;
    let i = p.segment - 1,
        l = saved.segments[i];
    if (!l) return;
    let fraction = 0;
    if (l.distance_m && l.direction) {
        const vectors = {
            forward: [1, 0],
            backward: [-1, 0],
            left: [0, 1],
            right: [0, -1]
        };
        let sx = 0,
            sy = 0;
        for (let j = 0; j < i; j++) {
            let a = saved.segments[j],
                v = vectors[a.direction];
            if (!v || a.distance_m === null) return;
            sx += v[0] * a.distance_m;
            sy += v[1] * a.distance_m
        }
        let v = vectors[l.direction];
        fraction = Math.max(0, Math.min(1, ((p.x - sx) * v[0] + (p.y - sy) * v[1]) / l.distance_m))
    }
    const a = point(l.from),
        b = point(l.to);
    if (a && b) {
        poseDot.setAttribute('cx', a[0] + (b[0] - a[0]) * fraction);
        poseDot.setAttribute('cy', a[1] + (b[1] - a[1]) * fraction)
    }
    document.querySelectorAll('#rows tr').forEach((tr, j) => tr.classList.toggle('current', j === i));
    $('segment').textContent = p.segment + ' / ' + saved.segments.length;
    $('elapsed').textContent = Number(p.elapsed || 0).toFixed(1) + ' s';
}
async function refresh() {
    try {
        let r = await fetch('/api/status');
        if (!r.ok) throw Error('服务不可用');
        let s = await r.json();
        robot = s.mode === 'robot';
        active = s.active;
        $('mode').textContent = robot ? '车载控制模式' : '离线编辑模式';
        if (!saved) renderEditor(s.config);
        $('state').textContent = active ? '执行中' : s.exit_code === null ? '待机' : s.telemetry.result?.completed_full_route ? '全程完成' : s.telemetry.result?.completed_requested_segments ? '所选段完成' : '任务已结束';
        $('sensors').textContent = robot ? '底盘模式 ' + (s.sensors.motion_mode ?? '—') + ' · 故障码 ' + (s.sensors.error_code ?? '—') + ' · 电压 ' + (s.sensors.battery_voltage ?? '—') + ' V' + (s.telemetry_age_s > 2 && active ? ' · 位置数据延迟' : '') : '本页可编辑、校验和导出；连接车载模式后才能启动。';
        $('log').textContent = s.log || '等待任务。';
        renderPose(s.telemetry);
        $('runs').textContent = '';
        s.runs.forEach(v => {
            let row = document.createElement('div');
            row.className = 'run';
            let span = document.createElement('span');
            span.textContent = v.name + ' · ' + (v.result.elapsed_s?.toFixed(2) ?? '—') + ' s · ' + (v.result.completed_full_route ? '全程完成' : v.result.reason);
            let a = document.createElement('a');
            a.textContent = '下载';
            a.href = '/api/download?run=' + encodeURIComponent(v.name);
            a.download = v.name + '.zip';
            row.append(span, a);
            $('runs').append(row)
        });
        if (!s.runs.length) $('runs').textContent = '暂无记录';
        buttons()
    } catch (e) {
        message('控制端连接中断：' + e.message + '。车载任务可能仍在执行；需要停车时使用实体停止装置。');
        $('startPrefix').disabled = true;
        $('startFull').disabled = true
    }
}
async function action(fn) {
    try {
        await fn()
    } catch (e) {
        message(e.message)
    }
}
$('entrySpeed').oninput = $('exitHold').oninput = change;
$('resetCorners').onclick = () => {
    $('entrySpeed').value = .19;
    $('exitHold').value = .20;
    change()
};
$('straightTrim').oninput = change;
$('cornerSpeed').oninput = change;
$('geometry').onchange = change;
$('startConfirm').onchange = buttons;
$('save').onclick = () => action(async () => {
    let p = collect();
    await post('save', p);
    renderEditor(p);
    message('设置已保存；尚未启动小车。')
});
$('preview').onclick = () => action(async () => {
    if (dirty) throw Error('请先保存设置');
    let p = await post('preview', {
        count: Number($('count').value)
    });
    $('previewText').textContent = '入弯上限 ' + p.meta.entry_speed_mps + ' m/s · 出弯限速 ' + p.meta.exit_hold_s + ' s\n' + p.segments.map((l, i) => (i + 1) + '. ' + l.name + '  ' + l.length_m.toFixed(3) + ' m  ' + l.speed_mps.toFixed(2) + ' m/s').join('\n');
    message('所选前缀计划有效。通道和整条路径仍须现场验证。')
});
$('check').onclick = () => action(async () => {
    await post('check');
    message('底盘检查通过；未发送运动指令。')
});
async function start(count) {
    if (dirty) throw Error('请先保存设置');
    await post('start', {
        count,
        confirmed: $('startConfirm').checked
    });
    $('startConfirm').checked = false;
    message('任务已手动启动');
    await refresh()
}
$('startPrefix').onclick = () => action(() => start(Number($('count').value)));
$('startFull').onclick = () => action(() => start(saved.segments.length));
$('stop').onclick = () => action(async () => {
    await post('stop');
    message('已请求停止；请观察小车停稳。')
});
$('export').onclick = () => {
    let b = new Blob([JSON.stringify(collect(), null, 2)], {
            type: 'application/json'
        }),
        a = document.createElement('a');
    a.href = URL.createObjectURL(b);
    a.download = '期末任务_分段设置.json';
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 1000)
};
$('importButton').onclick = () => $('importFile').click();
$('importFile').onchange = () => action(async () => {
    let file = $('importFile').files[0];
    if (!file) return;
    let p = JSON.parse(await file.text());
    await post('save', p);
    saved = null;
    await refresh();
    message('导入并保存完成')
});
$('applySpeed').onclick = () => {
    document.querySelectorAll('#rows .speed').forEach(n => n.value = $('speedAll').value);
    change()
};
fetch('/map.svg').then(r => r.text()).then(s => {
    $('map').innerHTML = s;
    drawRoute()
}).catch(e => message(e.message));
refresh();
setInterval(refresh, 1000);