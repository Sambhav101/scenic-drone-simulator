import ast, glob, sys
files=[f for f in glob.glob('**/*.py',recursive=True) if not f.startswith(('venv/','third_party/','review/','.'))]
for f in sorted(files):
    try: tree=ast.parse(open(f).read())
    except Exception as e: print(f,'PARSE ERROR',e); continue
    v=[]
    for n in tree.body:
        if isinstance(n,(ast.Assign,ast.AnnAssign,ast.AugAssign)):
            v.append((n.lineno,ast.unparse(n)[:90]))
        elif isinstance(n,ast.Expr) and not isinstance(n.value,ast.Constant):
            v.append((n.lineno,'[module-level stmt] '+ast.unparse(n)[:80]))
        elif isinstance(n,(ast.For,ast.While,ast.With,ast.Try)):
            v.append((n.lineno,'[module-level block] '+type(n).__name__))
        elif isinstance(n,ast.If) and '__main__' not in ast.unparse(n.test):
            v.append((n.lineno,'[module-level if] '+ast.unparse(n.test)[:60]))
    for sub in ast.walk(tree):
        if isinstance(sub,ast.Global): v.append((sub.lineno,'global '+','.join(sub.names)))
    print(f, 'OK' if not v else '')
    for x in v: print('   ',x)
