import java.nio.file.*;
import java.util.*;
import java.util.jar.JarFile;
import org.objectweb.asm.*;
import org.objectweb.asm.tree.*;

/** Check actual Mixin selectors against the original SRG jars, without starting Minecraft. */
public final class CheckHooks {
    static Object value(AnnotationNode annotation, String key) {
        for (int i=0; i<annotation.values.size(); i+=2)
            if (annotation.values.get(i).equals(key)) return annotation.values.get(i+1);
        return null;
    }

    static ClassNode read(byte[] bytes) {
        ClassNode node=new ClassNode();
        new ClassReader(bytes).accept(node, ClassReader.SKIP_FRAMES);
        return node;
    }

    static void check(ClassNode mixin, ClassNode target) {
        for (FieldNode field : mixin.fields) {
            if (field.visibleAnnotations==null) continue;
            for (var a : field.visibleAnnotations)
                if (a.desc.endsWith("/Shadow;")) field(target,field.name,field.desc);
        }
        for (MethodNode handler : mixin.methods) {
            if (handler.visibleAnnotations==null) continue;
            for (var a : handler.visibleAnnotations) {
                if (a.desc.endsWith("/Accessor;")) {
                    field(target,(String)value(a,"value"),Type.getReturnType(handler.desc).getDescriptor());
                    continue;
                }
                if (!(value(a,"method") instanceof List<?> selectors)) continue;
                for (Object selector : selectors) {
                    var matches=target.methods.stream().filter(m ->
                        selector.equals(m.name) || selector.equals(m.name+m.desc)).toList();
                    if (matches.size()!=1) throw new AssertionError(target.name+" "+selector);
                    MethodNode m=matches.get(0);
                    if (((m.access^handler.access)&Opcodes.ACC_STATIC)!=0)
                        throw new AssertionError("Static mismatch: "+selector);
                    if (a.desc.endsWith("/Redirect;")) {
                        Object expected=value((AnnotationNode)value(a,"at"),"target");
                        boolean found=false;
                        for (var insn : m.instructions)
                            if (insn instanceof MethodInsnNode call &&
                                expected.equals("L"+call.owner+";"+call.name+call.desc)) found=true;
                        if (!found) throw new AssertionError(selector+" missing "+expected);
                        redirects++;
                    }
                    hooks++;
                }
            }
        }
    }

    static int hooks, redirects, fields;
    static void field(ClassNode target,String name,String desc) {
        if (target.fields.stream().noneMatch(f->f.name.equals(name) && f.desc.equals(desc)))
            throw new AssertionError(target.name+" missing "+name+desc);
        fields++;
    }

    public static void main(String[] args) throws Exception {
        try (var vettura=new JarFile(args[1]); var vextris=new JarFile(args[2]);
             var files=Files.list(Path.of(args[0],"com/bamng/mixin"))) {
            for (var file : files.filter(p->p.toString().endsWith(".class")).toList()) {
                var mixin=read(Files.readAllBytes(file));
                if (mixin.invisibleAnnotations==null) continue;
                for (var a : mixin.invisibleAnnotations) {
                    if (!a.desc.endsWith("/Mixin;")) continue;
                    String name=value(a,"value") instanceof List<?> types ?
                        ((Type)types.get(0)).getInternalName() :
                        ((List<?>)value(a,"targets")).get(0).toString().replace('.','/');
                    var jar=name.startsWith("com/antaurora/vextris/") ? vextris : vettura;
                    try (var in=jar.getInputStream(jar.getJarEntry(name+".class"))) {
                        check(mixin,read(in.readAllBytes()));
                    }
                }
            }
        }
        System.out.printf("Mixin targets: %d selectors, %d redirects, %d fields%n",hooks,redirects,fields);
        if (hooks<19 || redirects<4 || fields<6) throw new AssertionError("Incomplete mixin scan");
    }
}
