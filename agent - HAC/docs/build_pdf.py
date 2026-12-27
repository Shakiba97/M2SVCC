"""LaTeX document -> HTML (pandoc, MathJax) -> PDF (headless Firefox via geckodriver).

usage: python build_pdf.py <in.tex> <workdir> <out.pdf>
(27 Dec 2026: from the scratch tex2pdf.py used for safety_section_fixed; adds numbered citations by first use,
"Table n." captions and unnumbered \\paragraph headings.)
No LaTeX engine on this PC, so pandoc + Firefox stand in for pdflatex.
"""
import base64, json, re, subprocess, sys, time, urllib.request
from pathlib import Path

src, work, out_pdf = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
clean = True
work.mkdir(parents=True, exist_ok=True)
t = src.read_text()

# ---- LaTeX preprocessing (copy only)
t = re.sub(r"\{\\rm ([A-Za-z]+)\}", r"\\mathrm{\1}", t)
t = t.replace("(\\HELD)", "(\\style{font-variant:small-caps}{\\text{held}})")
t = re.sub(r"\\paragraph\{([^}]*)\}", r"\\textbf{\1}", t)          # no numbered level-4 headings
# tables: "Table n." in front of each caption, in document order
tcnt = [0]
def tcap(m):
    tcnt[0] += 1
    return "\\caption{Table %d. " % tcnt[0]
t = re.sub(r"\\caption\{", tcap, t)
# citations: numbered by first citation, bibliography reordered to match
body, bibsrc = t.split("\\begin{thebibliography}")
order = []
for c in re.findall(r"\\cite\{([^}]*)\}", body):
    for k in (x.strip() for x in c.split(",")):
        if k not in order:
            order.append(k)
num = {k: i + 1 for i, k in enumerate(order)}
body = re.sub(r"~?\\cite\{([^}]*)\}", lambda m: "~[" + ", ".join(str(num[k.strip()]) for k in m.group(1).split(",")) + "]", body)
items = dict(re.findall(r"\\bibitem\{([^}]*)\}(.*?)(?=\\bibitem\{|\\end\{thebibliography\})", bibsrc, flags=re.S))
missing = [k for k in order if k not in items]
if missing:
    print("MISSING bibitems:", missing)
refs = "\n\n".join(f"[{num[k]}] " + items[k].strip() for k in order)
t = body + "\\section*{References}\n\n" + refs + "\n\n\\end{document}\n"
# numbered equations -> \\[ X \\tag{n} \\] in document order
cnt = [0]
def numbered(m):
    rows = [m.group(2)] if m.group(1) == "equation" else [r for r in re.split(r"\\\\\s*\n", m.group(2)) if r.strip()]
    outs = []
    for r in rows:
        cnt[0] += 1
        outs.append("\\[" + r + "\\tag{%d}\\]" % cnt[0])
    return "\n".join(outs)
t = re.sub(r"\\begin\{(equation|gather)\}(.*?)\\end\{\1\}", numbered, t, flags=re.S)
(work / "in.tex").write_text(t)
(work / "mjconf.html").write_text("""<script type="text/x-mathjax-config">
MathJax.Hub.Config({ TeX: { extensions: ["AMSmath.js", "AMSsymbols.js", "color.js"] },
  CommonHTML: { scale: 100 }, messageStyle: "none", showMathMenu: false });
</script>""")
link = work / "mathjax"
if not link.exists():
    link.symlink_to("/usr/share/javascript/mathjax")

r = subprocess.run([str(Path.home() / "anaconda3/bin/pandoc"), "-f", "latex", "-t", "html5", "--mathjax=mathjax/MathJax.js?config=TeX-AMS_CHTML", "-s",
                    "--number-sections", "--metadata", "title=" + src.stem, "-H", str(work / "mjconf.html"), str(work / "in.tex"),
                    "-o", str(work / "out.html")], capture_output=True, text=True)
if r.stderr.strip():
    print("pandoc:", r.stderr.strip())

# ---- HTML postprocessing
h = (work / "out.html").read_text()
h = re.sub(r'<header id="title-block-header">.*?</header>', "", h, flags=re.S)
h = re.sub(r"<strong>Assumption (\d+)</strong>", r"<strong>Assumption A\1</strong>", h)
css = """
<style>
@page { size: 8.5in 11in; margin: 0.9in 1in; }
html, body { font-family: "Liberation Serif", "Times New Roman", serif; font-size: 11pt; line-height: 1.35;
  color: #000; max-width: none; margin: 0; padding: 0; background: #fff; }
.MathJax_CHTML { font-size: 100% !important; }
h1 { font-size: 15pt; margin: 1.2em 0 0.5em; } h2 { font-size: 12.5pt; margin: 1.1em 0 0.4em; }
.center { text-align: center; margin-bottom: 1.2em; } .center p { font-size: 15pt; line-height: 1.3; }
table { border-collapse: collapse; margin: 0.6em auto; font-size: 9.5pt; } th, td { padding: 2px 6px; vertical-align: top; text-align: left; } thead th { border-bottom: 1px solid #000; } table { border-top: 1.5px solid #000; border-bottom: 1.5px solid #000; } caption { caption-side: top; font-size: 10pt; margin-bottom: 0.3em; text-align: left; }
.center p br + * , .center p { }
.eq { display: flex; align-items: center; margin: 0.6em 0; } .eq math { flex: 1; }
.eqno { min-width: 2.5em; text-align: right; }
.assumption, .lemma, .theorem, .definition, .remark, .proof { margin: 0.7em 0; }
p { margin: 0.45em 0; text-align: left; }
li { margin: 0.25em 0; }
</style>"""
h = h.replace("</head>", css + "\n</head>")
note = "" if clean else ('<p style="font-size:9pt;color:#555;text-align:center;margin-top:-0.6em">'
                         'Changes from the draft are in <span style="color:blue">blue</span>.</p>')
h = h.replace('<div class="center">', '<div class="center">', 1)
h = re.sub(r'(<div class="center">.*?</div>)', lambda m: m.group(1) + note, h, count=1, flags=re.S)
(work / "out.html").write_text(h)
print("equations numbered:", cnt[0])

# ---- print with headless Firefox (geckodriver)
srv = subprocess.Popen([sys.executable, "-m", "http.server", "8765", "--bind", "127.0.0.1", "-d", str(work)],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
gd = subprocess.Popen(["firefox.geckodriver", "--port", "4444"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
def call(method, path, body=None):
    req = urllib.request.Request("http://127.0.0.1:4444" + path, method=method,
                                 data=None if body is None else json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"})
    return json.loads(urllib.request.urlopen(req, timeout=120).read())
try:
    for _ in range(50):
        try:
            call("GET", "/status"); break
        except Exception:
            time.sleep(0.2)
    sid = call("POST", "/session", {"capabilities": {"alwaysMatch": {
        "moz:firefoxOptions": {"args": ["-headless"]}}}})["value"]["sessionId"]
    try:
        call("POST", f"/session/{sid}/url", {"url": "http://127.0.0.1:8765/out.html"})
        call("POST", f"/session/{sid}/execute/async", {"script":
             "var done = arguments[0]; MathJax.Hub.Queue(function () { setTimeout(function(){done(1);}, 300); });", "args": []})
        errs = call("POST", f"/session/{sid}/execute/sync", {"script":
             "return document.querySelectorAll('.MathJax_Error, merror').length;", "args": []})["value"]
        print("MathJax errors:", errs)
        pdf = call("POST", f"/session/{sid}/print", {
            "page": {"width": 21.59, "height": 27.94}, "margin": {"top": 2.0, "bottom": 2.0, "left": 2.3, "right": 2.3},
            "background": True, "shrinkToFit": False})["value"]
        out_pdf.write_bytes(base64.b64decode(pdf))
        print("wrote", out_pdf)
    finally:
        call("DELETE", f"/session/{sid}")
finally:
    gd.terminate(); srv.terminate()
