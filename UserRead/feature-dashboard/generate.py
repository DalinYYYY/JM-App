#!/usr/bin/env python3
"""从功能清单生成 GitHub 首页图、功能明细及独立看板。"""

import argparse
import csv
import json
import math
import re
import sys
from collections import Counter
from html import escape
from pathlib import Path, PurePosixPath
from urllib.parse import quote, urlsplit

DIR = Path(__file__).resolve().parent
ROOT = DIR.parents[1]
CATALOG = DIR / "features.csv"
START = "<!-- feature-status:start -->"
END = "<!-- feature-status:end -->"
FIELDS = ("id", "group", "subgroup", "name", "status", "scope", "verification", "summary", "sources")
STATUS = {"implemented": "已实现", "partial": "部分实现", "gap": "待补齐", "reserved": "预留", "candidate": "候选"}
VERIFICATION = {"source": "源码核对", "offline": "有离线用例", "pending": "待验证", "bench": "台架通过", "acceptance": "验收通过"}
SCOPES = {"固件", "固件可选编译", "Windows", "系统级", "待定板卡", "产品模组"}
CHART_COLORS = {
    "implemented": ("#466eb9", "#7fa6f4"),
    "partial": ("#a27332", "#e0ad66"),
    "gap": ("#b85e48", "#ed967f"),
    "reserved": ("#777370", "#a9a5a1"),
    "candidate": ("#527e70", "#81c0ad"),
}
STUDIO = "User/Tools/pyqt_gui/"
DOC_PATH = quote(DIR.relative_to(ROOT).as_posix(), safe="/")
RUN = f'python "{DIR.relative_to(ROOT).as_posix()}/generate.py"'
DASHBOARD = DIR / "dashboard.html"


def read_catalog():
    groups = {}
    seen = set()
    with CATALOG.open(encoding="utf-8-sig", newline="") as file:
        reader = csv.DictReader(file)
        if reader.fieldnames != list(FIELDS):
            raise ValueError("features.csv 的列名或顺序不一致")
        for row in reader:
            line = reader.line_num
            if None in row or any(row[field] is None for field in FIELDS):
                raise ValueError(f"features.csv 第 {line} 行列数错误")
            row = {key: value.strip() for key, value in row.items()}
            identifier = row["id"]
            if not re.fullmatch(r"[a-z0-9]+(?:-[a-z0-9]+)*", identifier) or identifier in seen:
                raise ValueError(f"第 {line} 行的 ID 无效或重复，{identifier}")
            seen.add(identifier)
            if any(not row[field] for field in FIELDS[:-1]):
                raise ValueError(f"{identifier} 缺少必填字段")
            status = row["status"]
            if status not in STATUS or row["scope"] not in SCOPES or row["verification"] not in VERIFICATION:
                raise ValueError(f"{identifier} 的状态、范围或验证值无效")
            if status in ("gap", "candidate", "reserved") and row["verification"] != "pending":
                raise ValueError(f"{identifier} 的待补齐或规划条目应使用 pending")
            sources = [path.strip() for path in row["sources"].split("|")] if row["sources"] else []
            if status not in ("gap", "candidate") and not sources:
                raise ValueError(f"{identifier} 缺少来源文件")
            for source in sources:
                path = PurePosixPath(source)
                if not source or path.is_absolute() or ".." in path.parts or "\\" in source or ":" in source:
                    raise ValueError(f"{identifier} 的来源需要使用仓库相对路径")
                if not source.startswith(STUDIO) and not (ROOT / source).is_file():
                    raise ValueError(f"{identifier} 的来源不存在，{source}")
            row["sources"] = sources
            groups.setdefault(row.pop("group"), []).append(row)
    if not groups:
        raise ValueError("features.csv 至少需要一个条目")
    return groups


def counts(features):
    return Counter(feature["status"] for feature in features)


def summary(counter):
    return (
        f"产品清单共 **{sum(counter.values())}** 项。"
        f"其中 **{counter['gap']}** 项待补齐、**{counter['implemented']}** 项已实现、"
        f"**{counter['partial']}** 项部分实现、**{counter['reserved']}** 项预留、"
        f"**{counter['candidate']}** 项候选。已实现按各条目的适用范围和证据登记。"
    )


def pages_url(home, override):
    if override is None:
        match = re.search(r"<!-- feature-status:pages (\S+) -->", home)
        return match[1] if match else ""
    if not override:
        return ""
    parsed = urlsplit(override)
    if parsed.scheme != "https" or not parsed.hostname or re.search(r'[<>()\s]', override):
        raise ValueError("交互看板地址需为有效的 HTTPS URL")
    return override


def update_home(home, stats, url):
    if home.count(START) != 1 or home.count(END) != 1 or home.index(START) > home.index(END):
        raise ValueError("首页功能统计标记缺失、重复或顺序错误")
    before, _, rest = home.partition(START)
    _, _, after = rest.partition(END)
    lines = [
        START, "", "## 关节电机模组产品看板", "",
        summary(stats), "",
        chart_picture(f"{DOC_PATH}/"), "",
    ]
    links = [
        f"[查看模块与三级功能清单]({DOC_PATH}/README.md#模块汇总)",
        f"[维护清单]({DOC_PATH}/features.csv)",
    ]
    if url:
        lines.insert(1, f"<!-- feature-status:pages {url} -->")
        links.insert(0, f"[打开交互看板]({url})")
    lines.extend([" · ".join(links), "", END])
    return before + "\n".join(lines) + after


def chart_picture(prefix=""):
    return "\n".join([
        "<picture>",
        f'  <source media="(prefers-color-scheme: dark)" srcset="{prefix}coverage-dark.svg">',
        f'  <img alt="关节电机模块覆盖图" src="{prefix}coverage.svg">',
        "</picture>",
    ])


def render_chart(groups, stats, *, dark=False):
    width = 940
    height = 205 + 31 * len(groups)
    maximum = max(map(len, groups.values()))
    total = sum(stats.values())
    theme = int(dark)
    background, surface, track = (("#ffffff", "#191919")[theme], ("#fafafa", "#1f1f1f")[theme],
                                  ("#efefef", "#2b2b2b")[theme])
    ink, muted, line = (("#161616", "#fdfdfd")[theme], ("#565656", "#b8b8b8")[theme],
                        ("#e9e9e9", "#373737")[theme])
    colors = {status: shades[theme] for status, shades in CHART_COLORS.items()}
    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" width="{width}" height="{height}" role="img" aria-labelledby="title desc">',
        '<title id="title">关节电机模组能力分布</title>',
        '<desc id="desc">按条目数比较各模块的实现情况和产品待补齐项。各项以实际验证证据为准。</desc>',
        f'<rect width="{width}" height="{height}" rx="14" fill="{background}"/>',
        f'<g font-family="system-ui, Microsoft YaHei, sans-serif" fill="{ink}">',
        '<text x="32" y="45" font-size="25" font-weight="700">关节电机模组能力分布</text>',
        f'<circle cx="71" cy="105" r="31" fill="none" stroke="{track}" stroke-width="9"/>',
    ]
    perimeter = math.tau * 31
    position = 0
    for index, (status, label) in enumerate(STATUS.items()):
        color = colors[status]
        value = stats[status]
        if value:
            length = perimeter * value / total
            gap = min(3, length / 2)
            lines.append(
                f'<circle cx="71" cy="105" r="31" transform="rotate(-90 71 105)" fill="none" '
                f'stroke="{color}" stroke-width="9" stroke-dasharray="{length - gap:.2f} {perimeter - length + gap:.2f}" '
                f'stroke-dashoffset="{-position:.2f}"/>'
            )
            position += length
        x = 133 + index * 157
        lines.extend([
            f'<rect x="{x}" y="82" width="143" height="46" rx="6" fill="{surface}" stroke="{line}"/>',
            f'<rect x="{x + 11}" y="101" width="8" height="8" rx="2" fill="{color}"/>',
            f'<text x="{x + 28}" y="110" font-size="13" fill="{muted}">{label}</text>',
            f'<text x="{x + 132}" y="111" text-anchor="end" font-size="17" font-weight="700">{value}</text>',
        ])
    lines.extend([
        f'<text x="71" y="110" text-anchor="middle" font-size="16" font-weight="700">{total}</text>',
        f'<path d="M32 151H908" stroke="{line}" stroke-width="1"/>',
        f'<text x="32" y="173" font-size="13" fill="{muted}">模块</text>',
        f'<text x="737" y="173" font-size="13" fill="{muted}">清单项</text>',
        f'<text x="854" y="173" font-size="13" fill="{muted}">待补齐</text>',
    ])
    for index, (name, features) in enumerate(groups.items()):
        y = 188 + 31 * index
        tally = counts(features)
        lines.extend([
            f'<text x="32" y="{y + 13}" font-size="15">{escape(name)}</text>',
            f'<rect x="237" y="{y + 3}" width="445" height="9" rx="4" fill="{track}"/>',
        ])
        offset = 0
        for status, color in colors.items():
            if tally[status]:
                length = 445 * tally[status] / maximum
                lines.append(f'<rect x="{237 + offset:.1f}" y="{y + 3}" width="{length:.1f}" height="9" fill="{color}"/>')
                offset += length
        lines.extend([
            f'<text x="737" y="{y + 13}" font-size="15">{len(features)}</text>',
            f'<text x="854" y="{y + 13}" font-size="15">{tally["gap"]}</text>',
        ])
    lines.extend(["</g>", "</svg>"])
    return "\n".join(lines) + "\n"


def proof(source):
    if source.startswith(STUDIO):
        return f"\x60{source[len(STUDIO):]}\x60"
    path = quote(source, safe="/")
    return f"[{PurePosixPath(source).name}](../../{path})"


def cell(text):
    return str(text).replace("|", r"\|").replace("\n", " ")


def source_counts():
    files = [
        ("协议目录条目（含预留及反馈）", "User/Protocol/docs/joint_motor_command_list.csv"),
        ("故障码表条目", "User/Tools/fault_param_gen/fault_param.csv"),
        ("MotorInfo 字段索引条目", "User/Tools/motor_info_gen/motor_info.csv"),
    ]
    lines = ["", "## 源码统计", "", "| 统计项 | 条目数 | 来源 |", "| --- | ---: | --- |"]
    for label, source in files:
        with (ROOT / source).open(encoding="utf-8-sig", newline="") as file:
            values = list(csv.DictReader(file))
        lines.append(f"| {label} | {len(values)} | {proof(source)} |")
        if label == "故障码表条目":
            enabled = sum(int(row["实现期"]) != 0 for row in values)
            lines.append(f"| 故障码表中实现期非零的条目 | {enabled} | {proof(source)} |")
    return lines


def render_details(groups, stats, url):
    lines = [
        "<!-- 由 generate.py 生成。请维护 features.csv。 -->",
        "# 关节电机模组产品看板", "",
        summary(stats), "",
        chart_picture(), "",
        "[功能清单 CSV](features.csv)",
    ]
    if url:
        lines.append(f"[交互看板]({url})")
    else:
        lines.extend(["", "下方表格可直接跳到对应模块的功能明细。交互版可在本地双击同目录的 \x60dashboard.html\x60 打开。"])
    lines.extend([
        "", "## 模块汇总", "",
        "| 模块 | 子类数 | 已实现 | 部分实现 | 待补齐 | 预留 | 候选 |", "| --- | ---: | ---: | ---: | ---: | ---: | ---: |",
    ])
    for name, features in groups.items():
        tally = counts(features)
        subgroup_count = len({feature["subgroup"] for feature in features})
        module_link = f"[{cell(name)}](#feature-module-{features[0]['id']})"
        lines.append("| " + " | ".join([module_link, str(subgroup_count), *(str(tally[status]) for status in STATUS)]) + " |")
    lines.extend(source_counts())
    lines.extend([
        "", "## 统计口径", "",
        "- **已实现** 在列出的适用范围内具有可用流程。可选编译功能按其配置条件登记。",
        "- **部分实现** 已接入部分流程，条目说明记录具体边界。",
        "- **待补齐** 产品侧还需落实能力、确认适用条件，或补齐产品级验收证据。已有方案、样机或试验资料的条目，需对应到具体型号、版本和判据再关闭。",
        "- **预留** 有协议定义、占位或默认关闭的代码路径。",
        "- **候选** 后续可评估的方向，条目说明包含拟验证的目标。候选日期和版本待立项确定。",
        "- **验证** 单独记录。源码核对、已有离线用例、台架通过和产品验收通过用于区分证据层级。台架及产品验收通过都需要对应记录。",
        "- **产品放行** 依据各型号的适用指标、测试覆盖和签核结果。清单图按条目数统计。",
        "- **适用范围** 按产品模组、固件、JM Studio 和系统集成归类。固件的构建开关或依赖条件写在条目说明内。",
        "- **产品验证范围** 按型号和应用确认电气、热安全及电磁兼容的适用要求。"
        " [电气、热与能量安全标准范围](https://webstore.iec.ch/en/publication/62103)"
        " · [电磁兼容标准范围](https://webstore.iec.ch/en/publication/65056)",
        "- **统计单位** 一条可独立核对的功能。协议目录和故障码表条目数用于查询，独立于功能数量。",
        "- **功能层级** 模块下按能力子类归档，具体功能作为第三级条目，状态和证据记录在功能项上。",
        "- **上位机证据** 路径相对 \x60User/Tools/pyqt_gui\x60，初版按主仓库记录的子模块提交 \x6027c611485381\x60 核对。",
    ])
    for name, features in groups.items():
        lines.extend(["", f'<a name="feature-module-{features[0]["id"]}"></a>', "", f"## {name}"])
        subgroups = {}
        for feature in features:
            subgroups.setdefault(feature["subgroup"], []).append(feature)
        for subgroup, items in subgroups.items():
            lines.extend(["", f"### {subgroup}", "",
                          "| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |",
                          "| --- | --- | --- | --- | --- | --- | --- |"])
            for feature in sorted(items, key=lambda item: list(STATUS).index(item["status"])):
                values = [feature["id"], feature["name"], STATUS[feature["status"]], feature["scope"],
                          VERIFICATION[feature["verification"]], feature["summary"],
                          "、".join(map(proof, feature["sources"])) or "—"]
                lines.append("| " + " | ".join(map(cell, values)) + " |")
    lines.extend([
        "", "## 维护方法", "",
        "日常编辑本目录的 [features.csv](features.csv)。一行对应一项可独立验收的功能。沿用已有 ID，将状态和验证证据随功能改动提交。",
        "", "| 字段 | 写法 |", "| --- | --- |",
        "| \x60id\x60 | 稳定的英文小写 ID，可用连字符分隔 |",
        "| \x60group\x60 / \x60subgroup\x60 / \x60name\x60 | 一级模块、二级子类、三级功能项名称 |",
        "| \x60status\x60 | \x60implemented\x60、\x60partial\x60、\x60gap\x60、\x60reserved\x60 或 \x60candidate\x60 |",
        "| \x60scope\x60 | \x60产品模组\x60、\x60固件\x60、\x60固件可选编译\x60、\x60Windows\x60、\x60系统级\x60 或 \x60待定板卡\x60 |",
        "| \x60verification\x60 | \x60source\x60、\x60offline\x60、\x60pending\x60、\x60bench\x60 或 \x60acceptance\x60 |",
        "| \x60summary\x60 | 当前边界或候选的验收点 |",
        "| \x60sources\x60 | 仓库相对路径，多项使用竖线分隔。候选和待补齐可留空 |",
        "", "修改清单后，运行以下命令更新首页、图表、明细和本地交互看板。直接双击 \x60dashboard.html\x60 即可使用。", "",
        "\x60\x60\x60powershell",
        RUN,
        "\x60\x60\x60", "",
        "GitHub Actions 会验证变更，并在配置的分支自动提交生成文件。"
        "如果默认分支规则禁止机器人推送，可本地生成后把生成结果与清单放在同一个 PR。",
        "", "### GitHub Pages", "",
        "交互页使用 GitHub Actions 发布。在仓库 Pages 设置选择 GitHub Actions，确认站点可见性后，"
        "设置仓库变量 \x60FEATURE_STATUS_PAGES_URL\x60 为站点根地址，再运行默认分支的「功能看板」工作流。"
        "首页会加入入口。若需要停止自动部署，清除该变量并重新运行工作流。",
        "", "Pages 的访问范围根据仓库设置及组织方案确定。"
        " [GitHub Pages 工作流](https://docs.github.com/en/pages/getting-started-with-github-pages/using-custom-workflows-with-github-pages)"
        " · [私有发布说明](https://docs.github.com/en/enterprise-cloud@latest/pages/getting-started-with-github-pages/about-privately-published-github-pages-sites)",
    ])
    return "\n".join(lines) + "\n"


def render_site(groups, repo_url):
    payload = json.dumps(
        {"groups": [{"name": name, "features": features} for name, features in groups.items()],
         "repository": repo_url, "statuses": STATUS, "verification": VERIFICATION, "colors": CHART_COLORS},
        ensure_ascii=False, separators=(",", ":"),
    ).replace("<", r"\u003c")
    template = DASHBOARD.with_suffix(".html.in").read_text(encoding="utf-8")
    if template.count("@@FEATURE_DATA@@") != 1:
        raise ValueError("dashboard.html.in 缺少唯一的数据标记")
    return "<!-- 由 generate.py 生成。请维护 features.csv 和 dashboard.html.in。 -->\n" + template.replace("@@FEATURE_DATA@@", payload)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--site-dir", type=Path, help="生成交互看板的目录")
    parser.add_argument("--check", action="store_true", help="只检查可提交的生成文件")
    parser.add_argument("--validate", action="store_true", help="校验清单与看板模板，跳过更新 README 和图")
    parser.add_argument("--pages-url", help="站点 HTTPS 地址，空字符串移除入口")
    parser.add_argument("--repo-url", default="", help="用于交互看板的代码来源链接")
    args = parser.parse_args()
    try:
        groups = read_catalog()
        stats = counts(feature for features in groups.values() for feature in features)
        html = render_site(groups, "")
        if args.site_dir:
            args.site_dir.mkdir(parents=True, exist_ok=True)
            site_html = render_site(groups, args.repo_url) if args.repo_url else html
            (args.site_dir / "index.html").write_bytes(site_html.encode("utf-8"))
        if not args.validate:
            home = ROOT / "README.md"
            content = home.read_text(encoding="utf-8")
            url = pages_url(content, args.pages_url)
            outputs = {
                home: update_home(content, stats, url),
                DIR / "README.md": render_details(groups, stats, url),
                DIR / "coverage.svg": render_chart(groups, stats),
                DIR / "coverage-dark.svg": render_chart(groups, stats, dark=True),
                DASHBOARD: html,
            }
            stale = [path for path, expected in outputs.items()
                     if not path.exists() or path.read_text(encoding="utf-8") != expected]
            if args.check and stale:
                raise ValueError(f"生成结果未更新，请运行 {RUN}")
            for path in stale:
                path.write_bytes(outputs[path].encode("utf-8"))
        print("功能清单", sum(stats.values()), "项", " / ".join(f"{STATUS[key]} {stats[key]}" for key in STATUS))
    except (ValueError, OSError) as error:
        print(error, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
