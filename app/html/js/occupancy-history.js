function createOccupancyDashboard(getAreas) {
    const select = document.getElementById('history-area');
    const latest = document.getElementById('history-latest');
    const updated = document.getElementById('history-updated');
    const notice = document.getElementById('history-notice');
    const legend = document.getElementById('history-legend');
    const canvas = document.getElementById('history-chart');
    const colors = ['#1976d2', '#d1495b', '#218559', '#a06500', '#7851a9',
                    '#00838f', '#aa4b17', '#58656f'];
    let data = null;
    let pending = false;
    let again = false;
    let refreshTimer = null;

    function areaName(report) {
        return typeof report.area === 'string' ? report.area : '';
    }

    function render() {
        if (!data) return;
        const areas = new Set(getAreas().filter(area => area.active !== false).map(area => area.name));
        if (!areas.size) areas.add('');
        data.history.forEach(report => areas.add(areaName(report)));
        data.latest.forEach(report => areas.add(areaName(report)));
        const selected = select.value;
        select.replaceChildren();
        for (const name of areas) {
            const option = document.createElement('option');
            option.value = name;
            option.textContent = name || 'Entire scene';
            select.appendChild(option);
        }
        if (areas.has(selected)) select.value = selected;

        const area = select.value;
        const report = data.latest.find(item => areaName(item) === area) ||
            data.history.filter(item => areaName(item) === area)
                .reduce((last, item) => !last || item.timestamp > last.timestamp ? item : last, null);
        latest.replaceChildren();
        if (report) {
            const labels = Object.keys(report.occupancy);
            if (!labels.length) latest.textContent = 'No objects reported';
            for (const label of labels) {
                const item = document.createElement('span');
                item.className = 'occupancy-value';
                item.textContent = `${label}: ${report.occupancy[label]}`;
                latest.appendChild(item);
            }
            updated.textContent = `Last report: ${new Date(report.timestamp).toLocaleString()}`;
        } else {
            latest.textContent = 'No report yet';
            updated.textContent = '';
        }
        notice.textContent = data.truncated
            ? 'History reached its 8,192-report memory limit; the graph may cover less than 24 hours.'
            : `History is kept in memory since ${new Date(data.started).toLocaleString()} and is cleared when the app restarts.`;
        drawChart(data.history.filter(item => areaName(item) === area), Date.now());
    }

    function drawChart(reports, now) {
        const ctx = canvas.getContext('2d');
        const width = canvas.width, height = canvas.height;
        const left = 56, right = 56, top = 18, bottom = 40;
        const graphW = width - left - right, graphH = height - top - bottom;
        const midnight = new Date(now);
        midnight.setHours(0, 0, 0, 0);
        const nextMidnight = new Date(midnight);
        nextMidnight.setDate(nextMidnight.getDate() + 1);
        const start = midnight.getTime();
        const span = nextMidnight.getTime() - start;
        const ordered = reports.filter(item => Number.isFinite(item.timestamp) &&
            item.timestamp <= now &&
            item.occupancy && typeof item.occupancy === 'object')
            .slice().sort((a, b) => a.timestamp - b.timestamp);
        const points = ordered.filter(item => item.timestamp >= start);
        const previous = ordered.filter(item => item.timestamp < start).pop();
        if (previous) points.unshift({ ...previous, timestamp: start });
        const labels = [...new Set(points.flatMap(item => Object.keys(item.occupancy)))].sort();
        let maximum = 1;
        for (const point of points)
            for (const value of Object.values(point.occupancy))
                if (typeof value === 'number' && Number.isFinite(value))
                    maximum = Math.max(maximum, value);

        ctx.clearRect(0, 0, width, height);
        ctx.font = '12px sans-serif';
        ctx.fillStyle = '#555';
        ctx.strokeStyle = '#ddd';
        ctx.textAlign = 'right';
        for (let i = 0; i <= 4; i++) {
            const y = top + graphH * i / 4;
            ctx.beginPath(); ctx.moveTo(left, y); ctx.lineTo(width - right, y); ctx.stroke();
            ctx.fillText((maximum * (4 - i) / 4).toFixed(1), left - 6, y + 4);
        }
        ctx.textAlign = 'center';
        for (let i = 0; i <= 4; i++) {
            const time = new Date(midnight);
            time.setHours(i * 6, 0, 0, 0);
            const hour = String((i * 6) % 24).padStart(2, '0');
            ctx.fillText(`${hour}:00`,
                         left + graphW * (time.getTime() - start) / span, height - 12);
        }
        legend.replaceChildren();
        if (!points.length) {
            legend.textContent = 'No reports available for today.';
            return;
        }
        labels.forEach((label, index) => {
            const color = colors[index % colors.length];
            const key = document.createElement('span');
            key.textContent = label;
            key.style.color = color;
            legend.appendChild(key);
            ctx.strokeStyle = color;
            ctx.fillStyle = color;
            ctx.lineWidth = 2;
            ctx.beginPath();
            let previousY = null;
            for (const point of points) {
                const x = left + graphW * (point.timestamp - start) / span;
                const value = Number(point.occupancy[label] ?? 0);
                const y = top + graphH * (1 - (Number.isFinite(value) ? value : 0) / maximum);
                if (previousY === null) ctx.moveTo(x, y);
                else { ctx.lineTo(x, previousY); ctx.lineTo(x, y); }
                previousY = y;
            }
            ctx.lineTo(left + graphW * (now - start) / span, previousY);
            ctx.stroke();
        });
    }

    async function refresh() {
        if (pending) { again = true; return; }
        pending = true;
        try {
            const response = await fetch('occupancyhistory', { cache: 'no-store' });
            if (!response.ok) throw new Error(`HTTP ${response.status}`);
            const result = await response.json();
            if (!Array.isArray(result.history) || !Array.isArray(result.latest) ||
                !Number.isFinite(result.started))
                throw new Error('Invalid occupancy history');
            data = result;
            render();
        } catch (error) {
            console.error('Unable to load occupancy history:', error);
            notice.textContent = 'Unable to load occupancy history; displayed data may be out of date.';
        } finally {
            pending = false;
            if (again) { again = false; schedule(); }
        }
    }

    function schedule() {
        if (refreshTimer !== null) return;
        refreshTimer = setTimeout(() => { refreshTimer = null; refresh(); }, 2000);
    }

    select.addEventListener('change', render);
    refresh();
    let interval = setInterval(refresh, 30000);
    window.addEventListener('pagehide', () => {
        clearInterval(interval);
        interval = null;
        if (refreshTimer !== null) clearTimeout(refreshTimer);
        refreshTimer = null;
    });
    window.addEventListener('pageshow', event => {
        if (event.persisted && interval === null) {
            interval = setInterval(refresh, 30000);
            refresh();
        }
    });
    return { schedule, render };
}
