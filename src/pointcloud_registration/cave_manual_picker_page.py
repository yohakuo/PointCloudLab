"""Current new-selection 2D point-picking page renderer."""
import json
from pathlib import Path

ASSETS = Path(__file__).resolve().parents[2] / "scripts/studies/cave_geometry/assets"


def panel(role,title):
    return f'''<section class="panel"><h2>{title}</h2><div class="tools">
<label>视图 <select id="{role}-view"><option value="uv">正面 u/v</option><option value="un">侧面 u/n</option><option value="vn">侧面 v/n</option></select></label>
<button id="{role}-fit">显示全部</button><button id="{role}-plus">放大 ＋</button><button id="{role}-minus">缩小 −</button>
<label>颜色 <select id="{role}-color"><option value="depth">观察深度 n</option><option value="rgb">原始 RGB</option></select></label></div>
<div class="stack"><canvas id="{role}-base"></canvas><canvas id="{role}-overlay" aria-label="{title}观察与选点区"></canvas></div>
<div class="tools"><label><input id="{role}-slice" type="checkbox">开启深度切片</label><label>中心 <input id="{role}-center" type="range" step="0.5"></label>
<label>厚度 <select id="{role}-width"><option value="10">10 mm</option><option value="20">20 mm</option><option value="40" selected>40 mm</option><option value="80">80 mm</option><option value="160">160 mm</option></select></label></div>
<p id="{role}-slice-label" class="small"></p><p id="{role}-status" class="small"></p><p id="{role}-hit" class="hit">拖动平移、滚轮放大；开启选点后单击实测点。投影重叠时请切片或换视图。</p></section>'''


def write_page(path,packet):
    template='''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>石窟人工选点·二维轻量版</title>
<style>body{font:15px system-ui,sans-serif;line-height:1.7;color:#24324a;background:#f3f5fa;margin:20px auto;padding:0 20px;max-width:1580px}h1{font-size:26px}h2{font-size:19px}.notice,aside{background:#dfedf0;padding:12px;border-radius:8px}.error{background:#ffe0df;padding:12px}.grid{display:grid;grid-template-columns:1fr 1fr;gap:16px}.panel{background:white;padding:12px;border-radius:10px;min-width:0}.stack{position:relative;aspect-ratio:720/520;background:#f7f8fc}.stack canvas{position:absolute;top:0;left:0;width:100%;height:100%;touch-action:none}.stack canvas:first-child{pointer-events:none}.tools{display:flex;flex-wrap:wrap;gap:8px;align-items:center;margin:12px 0}button,select,input{font:inherit;border:1px solid #b0bdcd;border-radius:5px;padding:5px;background:white}button{cursor:pointer}input[type=range]{width:130px}input[type=checkbox]{accent-color:#17716e}.small{font-size:12px;color:#53647c}.hit{font-size:13px;min-height:50px}.active{background:#fff0bd}table{border-collapse:collapse;width:100%;background:white}td,th{padding:7px;border:1px solid #ccd4e0;text-align:left}td input{box-sizing:border-box;width:100%;min-width:150px}textarea{width:100%;height:220px}img{max-width:100%}a{color:#127878}.test{padding:12px;background:#ffcf73;font-weight:bold}@media(max-width:950px){.grid{grid-template-columns:1fr}body{padding:0 10px}table{font-size:12px}}</style>
__TEST__<h1>人工初值：先辨认结构，再记录近似对应位置</h1>
<aside>本页使用新框选的 4,490 个 FAST 点及完整 INSPIRE 精扫，并绑定本次采用的参数。本页不加载 Plotly 或 WebGL；点击只更新独立标记层，保留全部原始点目录。两侧视图独立，相同屏幕位置没有对应含义。</aside>
<ol><li><b>先不急着选满。</b>先找两侧都能辨认的一处结构位置。优先实测凹口、凸起、转折等局部位置；这些只是寻找线索，并非已确认本数据存在相应特征。不要选矩形裁剪边或阈值交界。</li>
<li>拖动平移、滚轮放大；分别切换正面和侧面。重叠遮挡时勾选深度切片、移动中心并缩小厚度。选中标记会随视图保留，方便检查是不是点到了另一层。</li>
<li>点击“开始选点”，选 P1，两侧各选一处你认为相同的实物位置。采样点不需要严格重合；所指位置应一致，并记录不确定性。人工初值后仍需检验，不能据此假定 GICP 一定成功。</li>
<li>可以先只试 1–2 对并保存草稿。正式初值仍需约 4–6 对分散、避免共线的可靠点；无法辨认时保存现状，不猜测、不强凑，不会自动计算配准。</li></ol>
<div class="tools"><button id="start">开始选点</button><label><input id="selection-mode" type="checkbox">记录点击</label><button id="undo">撤销上次选择</button></div>
<p>当前点对：<b id="active-pair">P1</b>；完成 <span id="pair-count">0 / 4–6 对</span></p><p id="message" class="notice">准备观察；点击开始选点后才记录。</p><p id="loading">加载原始点目录…</p>
<div class="grid">__PANELS__</div>
<h2>点对记录</h2><p>选 P1–P6 后再点击两侧。把握程度应反映真实判断；深度跨度是当前投影点击邻域的诊断，不是定位误差。</p>
<div style="overflow:auto"><table><thead><tr><th>当前</th><th>FAST 原始行</th><th>INSPIRE 原始行</th><th>对应把握</th><th>所指实物位置</th><th>操作</th></tr></thead><tbody id="pair-rows"></tbody></table></div>
<div class="tools"><button id="save-draft">保存草稿（不足四对也可以）</button><label>恢复本页草稿 <input id="load-draft" type="file" accept=".json"></label><button id="export-pairs">导出完整点对 JSON</button></div><p id="storage-status" class="small">草稿仅适用于本次新选区目录；旧版点对不能导入。计时包括观察、思考和暂停。</p>
<section id="export-area" hidden><h2>JSON 导出备份</h2><p>下载失败时可复制完整内容保存。</p><textarea id="export-json" readonly></textarea></section>
<details><summary>新选区参考图（不是逐点对应）</summary><img src="references/new_worksets.png"><p>新青框是用户确认的拟配准小佛区域；具体点对仍需人工判断。框选边缘不作实物边缘，也没有独立真值。</p></details>
<p>粗侧全部 4,490 点、精细侧固定 90,000 个显示点；精侧显示采样不改变完整工作范围或冻结求解及评价点集。未对形状插值或补面。光栅化显示保留每个像素正向深度较大的点，点击按投影距离找实际原始点；重叠时需切片核查。</p>
<p><a href="frozen_configuration.json">本次冻结配置</a> · <a href="manual_selection_guide.md">本版说明与限制</a></p>
<script id="point-packet" type="application/json">__PACKET__</script><script>__MODEL__</script><script>__RENDERER__</script><script>__UI__</script></html>'''
    replacements={'__TEST__':'<div class="test">合成 UI 测试，不能作为真实点对提交。</div>' if packet['test_fixture'] else '',
        '__PANELS__':panel('coarse','FAST 粗侧')+panel('fine','INSPIRE 精细侧'),
        '__PACKET__':json.dumps(packet,ensure_ascii=False,separators=(',',':')).replace('<','\\u003c').replace('>','\\u003e'),
        '__MODEL__':(ASSETS/'manual_picker_model.js').read_text(encoding='utf-8'),
        '__RENDERER__':(ASSETS/'manual_picker_2d.js').read_text(encoding='utf-8'),
        '__UI__':(ASSETS/'manual_picker_2d_ui.js').read_text(encoding='utf-8')}
    for k,v in replacements.items():template=template.replace(k,v)
    path.write_text(template,encoding='utf-8')
