import markdown
from weasyprint import HTML

md_file = "project_analysis.md"
pdf_file = "project_analysis.pdf"

with open(md_file, "r", encoding="utf-8") as f:
    md_text = f.read()

html_body = markdown.markdown(md_text, extensions=["tables", "fenced_code", "codehilite"])

html = f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<style>
  body {{
    font-family: "Microsoft YaHei", "SimHei", "Noto Sans SC", sans-serif;
    max-width: 800px;
    margin: 40px auto;
    padding: 20px;
    color: #222;
    line-height: 1.8;
    font-size: 14px;
  }}
  h1 {{
    font-size: 26px;
    border-bottom: 3px solid #1a5276;
    padding-bottom: 10px;
    color: #1a5276;
    margin-top: 0;
  }}
  h2 {{
    font-size: 20px;
    border-bottom: 2px solid #2980b9;
    padding-bottom: 6px;
    color: #2471a3;
    margin-top: 30px;
  }}
  h3 {{
    font-size: 16px;
    color: #2e86c1;
    margin-top: 20px;
  }}
  table {{
    border-collapse: collapse;
    width: 100%;
    margin: 15px 0;
    font-size: 13px;
  }}
  th {{
    background-color: #1a5276;
    color: white;
    padding: 8px 10px;
    text-align: left;
  }}
  td {{
    border: 1px solid #ddd;
    padding: 6px 10px;
  }}
  tr:nth-child(even) {{ background-color: #f2f8fd; }}
  code {{
    background: #f4f4f4;
    padding: 2px 6px;
    border-radius: 3px;
    font-family: "Consolas", "Courier New", monospace;
    font-size: 13px;
  }}
  pre {{
    background: #2d3436;
    color: #dfe6e9;
    padding: 15px;
    border-radius: 5px;
    overflow-x: auto;
    font-size: 12px;
    line-height: 1.5;
  }}
  pre code {{
    background: none;
    color: inherit;
    padding: 0;
  }}
  hr {{ border: none; border-top: 1px solid #ddd; margin: 25px 0; }}
  ul, ol {{ padding-left: 24px; }}
  li {{ margin: 4px 0; }}
  strong {{ color: #1a5276; }}
  blockquote {{
    border-left: 4px solid #2980b9;
    padding-left: 15px;
    color: #555;
    margin: 15px 0;
  }}
</style>
</head>
<body>
{html_body}
</body>
</html>"""

HTML(string=html).write_pdf(pdf_file)
print(f"PDF generated: {pdf_file}")
