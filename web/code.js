'use strict';

const byId = id => document.getElementById(id);
const tree = byId('file-tree');
const detail = byId('file-detail');
const search = byId('search');
const status = byId('catalog-status');
const refresh = byId('refresh');
const nodes = new Map();
const expanded = new Set(['', 'core']);
let catalog = null;
let selectedPath = '';

function element(tag, className, text) {
  const node = document.createElement(tag);
  if (className) node.className = className;
  if (text !== undefined) node.textContent = text;
  return node;
}

function indexNode(node) {
  nodes.set(node.path, node);
  for (const child of node.children || []) indexNode(child);
}

function fileCount(node) {
  return node.kind === 'file' ? 1 : node.children.reduce((sum, child) => sum + fileCount(child), 0);
}

function matches(node, query) {
  return [node.name, node.path, node.title, node.summary,
    ...(node.functions || []).map(fn => `${fn.name} ${fn.summary}`)].join(' ').toLowerCase().includes(query);
}

function hasMatch(node, query) {
  return !query || matches(node, query) || (node.children || []).some(child => hasMatch(child, query));
}

function fileIcon(node) {
  if (node.extension === '.c') return element('span', 'file-icon', 'C');
  if (node.extension === '.h') return element('span', 'file-icon header', 'H');
  if (node.extension === '.md') return element('span', 'file-icon document', 'M');
  return element('span', 'file-icon build', '◇');
}

function renderTree() {
  if (!catalog) return;
  const query = search.value.trim().toLowerCase();
  let visibleFiles = 0;

  function branch(node, inheritedMatch = false) {
    if (!inheritedMatch && !hasMatch(node, query)) return null;
    const item = element('li');
    let row;
    if (node.kind === 'directory') {
      const group = element('details');
      group.open = query ? true : expanded.has(node.path);
      row = element('summary', 'tree-row');
      row.append(element('span', 'chevron'), element('span', 'folder-icon'),
        element('span', 'tree-name', node.name), element('span', 'row-count', String(fileCount(node))));
      group.append(row);
      const list = element('ul');
      const includeChildren = inheritedMatch || Boolean(query && matches(node, query));
      for (const child of node.children) {
        const rendered = branch(child, includeChildren);
        if (rendered) list.append(rendered);
      }
      group.append(list);
      group.addEventListener('toggle', () => {
        if (!group.isConnected || search.value.trim()) return;
        if (group.open) expanded.add(node.path);
        else expanded.delete(node.path);
      });
      item.append(group);
    } else {
      visibleFiles++;
      row = element('button', 'tree-row file-button');
      row.type = 'button';
      row.append(fileIcon(node), element('span', 'tree-name', node.name));
      item.append(row);
    }
    row.dataset.path = node.path;
    row.title = `user_jhh${node.path ? '/' + node.path : ''} — ${node.title}`;
    if (node.path === selectedPath) row.setAttribute('aria-current', 'true');
    row.addEventListener('click', () => selectNode(node.path));
    return item;
  }

  const list = element('ul');
  const root = branch(catalog.root);
  if (root) list.append(root);
  tree.replaceChildren(list);
  byId('tree-empty').hidden = Boolean(root);
  byId('tree-count').textContent = query
    ? `${visibleFiles} / ${catalog.counts.files} 个文件`
    : `${catalog.counts.folders} 个目录 · ${catalog.counts.files} 个文件`;
}

function navigate(path) {
  const parts = path.split('/');
  expanded.add('');
  for (let index = 1; index <= parts.length; index++) {
    const candidate = parts.slice(0, index).join('/');
    if (nodes.has(candidate) && nodes.get(candidate).kind === 'directory') expanded.add(candidate);
  }
  selectNode(path);
  renderTree();
}

function selectNode(path, updateHash = true) {
  const node = nodes.get(path);
  if (!node) return;
  selectedPath = path;
  for (const row of tree.querySelectorAll('.tree-row')) {
    if (row.dataset.path === path) row.setAttribute('aria-current', 'true');
    else row.removeAttribute('aria-current');
  }
  if (updateHash) history.replaceState(null, '', `/code${path ? '#' + encodeURIComponent(path) : ''}`);
  renderDetail(node);
}

function section(title, count) {
  const block = element('section', 'detail-section');
  const heading = element('h2', '', title);
  if (count !== undefined) heading.append(element('small', '', String(count)));
  block.append(heading);
  return block;
}

function renderDetail(node) {
  const crumbs = element('nav', 'detail-breadcrumb');
  crumbs.setAttribute('aria-label', '当前文件路径');
  const parts = ['user_jhh', ...(node.path ? node.path.split('/') : [])];
  parts.forEach((part, index) => {
    if (index) crumbs.append(element('span', '', '›'));
    if (index === parts.length - 1) crumbs.append(element('span', 'crumb-current', part));
    else {
      const button = element('button', '', part);
      button.type = 'button';
      button.addEventListener('click', () => navigate(parts.slice(1, index + 1).join('/')));
      crumbs.append(button);
    }
  });
  const body = element('div', 'detail-body');
  const kicker = element('div', 'file-kicker');
  const type = node.kind === 'directory' ? 'DIRECTORY' : node.extension === '.h' ? 'HEADER' : node.extension === '.c' ? 'SOURCE' : 'DOCUMENT / BUILD';
  kicker.append(element('span', '', node.kind === 'directory' ? '▤' : node.extension.slice(1).toUpperCase()), element('span', '', type));
  body.append(kicker, element('h2', 'detail-title', node.name), element('p', 'detail-subtitle', node.title));
  const meta = element('div', 'detail-meta');
  if (node.kind === 'directory') {
    const folders = node.children.filter(child => child.kind === 'directory').length;
    meta.append(element('span', '', `${folders} 个直接子目录`), element('span', '', `${fileCount(node)} 个文件`));
  } else {
    meta.append(element('span', '', `${node.lines} 行`), element('span', '', node.size < 1024 ? `${node.size} B` : `${(node.size / 1024).toFixed(1)} KB`));
    if (node.extension === '.h') meta.append(element('span', '', '接口 / 类型 / 常量'));
    if (node.extension === '.c') meta.append(element('span', '', '函数实现'));
  }
  body.append(meta);
  const purpose = element('section', 'purpose-card');
  purpose.append(element('h2', '', '主要作用'), element('p', '', node.summary));
  body.append(purpose);

  if (node.kind === 'directory') {
    if (!node.path) {
      const stats = element('div', 'layer-strip');
      for (const [count, label] of [[catalog.counts.files, '当前文件'], [catalog.counts.folders, '目录与子目录'], [5, '核心分层']]) {
        const box = element('div');
        box.append(element('strong', '', String(count)), element('span', '', label));
        stats.append(box);
      }
      body.append(stats);
    }
    const directorySection = section('目录内容', node.children.length);
    const cards = element('div', 'directory-grid');
    for (const child of node.children) {
      const card = element('button', 'directory-card');
      card.type = 'button';
      card.append(element('strong', '', child.name + (child.kind === 'directory' ? '/' : '')), element('small', '', child.title));
      card.addEventListener('click', () => navigate(child.path));
      cards.append(card);
    }
    if (node.children.length) directorySection.append(cards);
    else directorySection.append(element('p', 'detail-subtitle', '当前目录为空。'));
    body.append(directorySection);
  } else {
    if (node.details.length) {
      const responsibilities = section('职责说明');
      const list = element('ul', 'responsibilities');
      for (const item of node.details) list.append(element('li', '', item));
      responsibilities.append(list);
      body.append(responsibilities);
    }
    if (node.functions.length) {
      const functions = section(node.extension === '.h' ? '接口与内联函数' : '文件中的函数', node.functions.length);
      const list = element('div', 'function-list');
      for (const fn of node.functions) {
        const row = element('div', 'function-row');
        const top = element('div', 'function-top');
        top.append(element('code', '', fn.name + '()'), element('span', 'scope-tag', fn.scope === 'private' ? '文件内使用' : '模块接口'));
        row.append(top);
        row.append(element('p', '', fn.summary || '此函数的作用说明尚未补充。'));
        list.append(row);
      }
      functions.append(list);
      body.append(functions);
    }
    const pairExtension = node.extension === '.c' ? '.h' : node.extension === '.h' ? '.c' : null;
    const pairPath = pairExtension ? node.path.slice(0, -2) + pairExtension : null;
    if (pairPath && nodes.has(pairPath)) {
      const pairSection = section('配套文件');
      const button = element('button', 'directory-card');
      button.type = 'button';
      button.append(element('strong', '', nodes.get(pairPath).name), element('small', '', pairExtension === '.h' ? '查看接口与数据结构' : '查看函数实现职责'));
      button.addEventListener('click', () => navigate(pairPath));
      pairSection.append(button);
      body.append(pairSection);
    }
  }
  body.append(element('p', 'detail-note', '目录与函数名从当前文件读取；职责说明用于理解模块分工。新增或移动文件后，点击“刷新目录”即可重新读取。'));
  detail.replaceChildren(crumbs, body);
  detail.scrollTop = 0;
}

function hashPath() {
  try { return decodeURIComponent(location.hash.slice(1)); }
  catch { return ''; }
}

async function loadCatalog() {
  refresh.disabled = true;
  tree.setAttribute('aria-busy', 'true');
  status.textContent = '正在读取 user_jhh…';
  try {
    const response = await fetch('/api/code-tree', {cache: 'no-store'});
    const data = await response.json();
    if (!response.ok) throw new Error(data.error || `读取失败（HTTP ${response.status}）`);
    if (!data.root || !data.counts) throw new Error('目录数据格式不正确');
    catalog = data;
    nodes.clear();
    indexNode(data.root);
    const requested = hashPath();
    selectedPath = nodes.has(requested) ? requested : '';
    if (selectedPath) navigate(selectedPath);
    else { renderTree(); selectNode('', false); }
    status.textContent = `已读取 ${data.counts.files} 个文件`;
  } catch (error) {
    status.textContent = '目录读取失败，可点击刷新重试';
    if (!catalog) detail.replaceChildren(element('p', 'detail-error', `暂时无法读取代码目录：${error.message}。请确认网页服务已更新并重新启动。`));
  } finally {
    refresh.disabled = false;
    tree.setAttribute('aria-busy', 'false');
  }
}

refresh.addEventListener('click', loadCatalog);
search.addEventListener('input', renderTree);
search.addEventListener('keydown', event => {
  if (event.key === 'Escape') { search.value = ''; renderTree(); }
});
byId('expand-all').addEventListener('click', () => {
  for (const node of nodes.values()) if (node.kind === 'directory') expanded.add(node.path);
  renderTree();
});
byId('collapse-all').addEventListener('click', () => {
  search.value = '';
  expanded.clear();
  expanded.add('');
  renderTree();
});
document.addEventListener('keydown', event => {
  if (event.key === '/' && !event.ctrlKey && !event.metaKey && !event.altKey && !event.target.closest('input, textarea, [contenteditable="true"]')) {
    event.preventDefault(); search.focus();
  }
});
window.addEventListener('hashchange', () => navigate(hashPath()));
loadCatalog();
