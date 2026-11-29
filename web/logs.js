const byId = id => document.getElementById(id);
const rows = byId('log-rows');
const empty = byId('log-empty');
const status = byId('log-status');
const refresh = byId('log-refresh');
const download = byId('log-download');
const clock = byId('log-clock');
const clear = byId('log-clear');
const more = byId('log-more');

const dateFormat = new Intl.DateTimeFormat('zh-CN', {
  year: 'numeric', month: '2-digit', day: '2-digit',
  hour: '2-digit', minute: '2-digit', second: '2-digit', hourCycle: 'h23'
});
let files = [];
let selected = null;
let next = null;
let busy = false;
let detailsVersion = 0;
let token = '';

async function request(url, options) {
  const response = await fetch(url, {cache: 'no-store', ...options});
  if (url === '/api/sd-logs/clear' && response.status === 404) {
    throw new Error('当前网页服务没有清除接口。请结束并重新运行 VS Code 中的「Web: 启动本地飞行控制台」。');
  }
  if (!response.ok) {
    const failure = await response.json().catch(() => ({}));
    if (url.startsWith('/api/sd-logs?') && failure.error === '板端返回了无效的日志名') {
      throw new Error('当前网页服务拒绝了日志文件名。若刚更新固件，请结束并重新运行 VS Code 中的「Web: 启动本地飞行控制台」。');
    }
    throw new Error(failure.error || `请求失败（HTTP ${response.status}）`);
  }
  return response;
}

function logDate(name) {
  const match = /^(\d{4}-\d\d-\d\d)_(\d\d)-(\d\d)-(\d\d)Z_/.exec(name);
  if (!match) return null;
  const date = new Date(`${match[1]}T${match[2]}:${match[3]}:${match[4]}Z`);
  return Number.isFinite(date.valueOf()) ? date : null;
}

function formatSize(bytes) {
  if (bytes < 1024) return `${bytes} B`;
  if (bytes < 1024 ** 2) return `${(bytes / 1024).toFixed(1)} KiB`;
  return `${(bytes / 1024 ** 2).toFixed(1)} MiB`;
}

function updateActions() {
  refresh.disabled = busy;
  download.disabled = busy || selected === null;
  clock.disabled = busy || !token;
  clear.disabled = busy || !token || files.length === 0;
  more.disabled = busy;
  more.hidden = next === null;
}

function select(name) {
  selected = name;
  for (const row of rows.rows) {
    const active = row.dataset.name === name;
    row.classList.toggle('selected', active);
    row.querySelector('input').checked = active;
  }
  updateActions();
}

function render() {
  rows.replaceChildren();
  for (const [index, file] of files.entries()) {
    const row = rows.insertRow();
    row.dataset.name = file.name;
    const choice = document.createElement('input');
    choice.type = 'radio';
    choice.name = 'log-selection';
    choice.setAttribute('aria-label', `选择 ${file.name}`);
    choice.addEventListener('change', () => select(file.name));
    row.insertCell().append(choice, ` ${index + 1}`);
    const date = logDate(file.name);
    row.insertCell().textContent = date ? dateFormat.format(date) : '日期未知';
    file.sizeCell = row.insertCell();
    file.sizeCell.textContent = file.size === undefined ? '—' : formatSize(file.size);
    row.insertCell().textContent = '可用';
    row.insertCell().textContent = file.name;
    row.addEventListener('click', () => select(file.name));
  }
  if (!files.some(file => file.name === selected)) selected = null;
  select(selected);
  empty.hidden = files.length > 0;
}

async function loadSizes() {
  const version = ++detailsVersion;
  for (const file of files) {
    if (version !== detailsVersion || busy) break;
    if (file.size !== undefined) continue;
    try {
      const response = await request(`/api/sd-logs/size?name=${encodeURIComponent(file.name)}`);
      const {size} = await response.json();
      if (version !== detailsVersion) break;
      file.size = size;
      file.sizeCell.textContent = formatSize(size);
    } catch {
      if (version === detailsVersion) file.sizeCell.title = '暂时无法读取文件大小，可刷新重试';
    }
  }
}

async function list(offset) {
  const response = await request(`/api/sd-logs?offset=${offset}`);
  const result = await response.json();
  const byName = new Map(offset === 0 ? [] : files.map(file => [file.name, file]));
  for (const name of result.files) {
    if (!byName.has(name)) byName.set(name, {name});
  }
  files = [...byName.values()].sort((a, b) => {
    const aTime = logDate(a.name);
    const bTime = logDate(b.name);
    return (bTime ? bTime.valueOf() : 0) - (aTime ? aTime.valueOf() : 0) ||
      b.name.localeCompare(a.name);
  });
  next = result.next;
  render();
  empty.textContent = result.storage === 0 ? (result.detail || '请插卡并确认 STM32 正在运行。') : 'SD 卡暂无日志。';
  const card = result.detail || ['等待 SD 卡', '正在记录', '写入已停止', '记录已停止，下次上电继续'][result.storage];
  const time = ['时钟待同步', '时间已同步，仅本次上电', 'RTC 时间已设置'][result.clock];
  const invalidNames = result.invalid_names ? `本页有 ${result.invalid_names} 个文件名无法识别` : '';
  status.textContent = [card, time, `已加载 ${files.length} 份`, invalidNames, result.clear_hint].filter(Boolean).join(' · ');
}

async function run(action) {
  if (busy) return;
  busy = true;
  ++detailsVersion;
  updateActions();
  try {
    if (action === 'download') {
      const name = selected;
      status.textContent = `正在读取 ${name}…`;
      const response = await request(`/api/sd-logs/download?name=${encodeURIComponent(name)}`);
      const url = URL.createObjectURL(await response.blob());
      const link = document.createElement('a');
      link.href = url;
      link.download = name;
      document.body.append(link);
      link.click();
      link.remove();
      setTimeout(() => URL.revokeObjectURL(url), 30000);
      status.textContent = `已交给浏览器保存 ${name}`;
    } else if (action === 'clear') {
      status.textContent = '正在清除 SD 卡日志…';
      const response = await request('/api/sd-logs/clear', {
        method: 'POST',
        headers: {'Content-Type': 'application/json', 'X-Flight-Token': token},
        body: JSON.stringify({confirm: 'clear-sd-logs'})
      });
      const result = await response.json();
      files = [];
      next = null;
      render();
      empty.textContent = 'SD 卡暂无日志。';
      status.textContent = `已清除 ${result.deleted} 份日志。下次上电从 00000 开始记录。`;
    } else {
      status.textContent = action === 'clock'  ? '正在同步时间…' : '正在读取日志列表…';
      if (!token) {
        const bootstrap = await request('/api/bootstrap');
        token = (await bootstrap.json()).token;
      }
      if (action === 'clock') {
        await request('/api/sd-logs/time', {
          method: 'POST', headers: {'X-Flight-Token': token}, body: ''
        });
      }
      await list(action === 'more' ? next : 0);
    }
  } catch (error) {
    status.textContent = error.message;
    if (!files.length) empty.textContent = '暂时无法读取 SD 卡日志。';
  } finally {
    busy = false;
    updateActions();
    if (files.some(file => file.size === undefined)) loadSizes();
  }
}

refresh.addEventListener('click', () => run('refresh'));
download.addEventListener('click', () => run('download'));
clock.addEventListener('click', () => run('clock'));
clear.addEventListener('click', () => {
  if (window.confirm('清除 SD 卡中所有记录日志（包括当前日志）？此操作无法撤销，本次记录会停止。')) {
    run('clear');
  }
});
more.addEventListener('click', () => run('more'));
run('refresh');
