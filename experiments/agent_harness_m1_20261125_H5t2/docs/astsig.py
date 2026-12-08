import ast,sys,hashlib
for fn in sys.argv[1:]:
    t=ast.parse(open(fn).read())
    for n in ast.walk(t):
        if isinstance(n,(ast.Module,ast.FunctionDef,ast.ClassDef,ast.AsyncFunctionDef)) and n.body and isinstance(n.body[0],ast.Expr) and isinstance(getattr(n.body[0],'value',None),ast.Constant) and isinstance(n.body[0].value.value,str):
            n.body=n.body[1:] or [ast.Pass()]
    print(hashlib.sha256(ast.dump(t).encode()).hexdigest()[:16], fn)
