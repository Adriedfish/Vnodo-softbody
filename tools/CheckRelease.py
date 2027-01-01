from pathlib import Path
import hashlib, json, re, zipfile, sys
version=sys.argv[1]
assert re.fullmatch(r'[0-9A-Za-z.-]+',version)
jar=Path('build/libs')/f'vnodo-{version}.jar'
with zipfile.ZipFile(jar) as z:
    assert z.testzip() is None
    names=set(z.namelist())
    assert len(names)==len(z.namelist())
    assert not any(n.startswith(('com/antaurora/','assets/vettura/','assets/vextris/')) or n.endswith('.jar') for n in names)
    mod=z.read('META-INF/mods.toml').decode()
    assert f'version="{version}"' in mod and 'modId="vnodo"' in mod
    import tomllib
    deps=tomllib.loads(mod)['dependencies']['vnodo']
    pins=[d for d in deps if d['modId']=='vettura']
    assert len(pins)==1 and pins[0]['versionRange']=='[1.2.9]', pins
    assert pins[0]['mandatory'] is True and pins[0]['side']=='BOTH' and pins[0]['ordering']=='AFTER'
    assert version in z.read('META-INF/MANIFEST.MF').decode()
    mix=json.loads(z.read('vnodo.mixins.json'))
    for m in mix['client']:
        assert (mix['package']+'.'+m).replace('.','/')+'.class' in names,m
    for f in ['README.md','CHANGELOG.md','LICENSE.txt','COPYRIGHT-NOTICE.txt']:
        assert z.read(f)==Path('src/main/resources',f).read_bytes(),f
    for f in ['README.md','CHANGELOG.md']:
        assert version in z.read(f).decode()
    for name in ['BcCoupledStep','BcFrameContact','BcKernel','BcShell','PanelFolds']:
        assert 'com/bamng/core/'+name+'.class' in names
    for f in Path('src/test/java').rglob('*.java'):
        assert f.relative_to('src/test/java').with_suffix('.class').as_posix() not in names
    print(f'Checked {len(names)} entries, {len(mix["client"])} mixins')
print(hashlib.sha256(jar.read_bytes()).hexdigest(),jar.name)
