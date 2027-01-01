import java.io.*;
import java.nio.file.*;
import java.util.*;
import java.util.jar.*;
import org.objectweb.asm.*;
import org.objectweb.asm.commons.*;
import org.apache.maven.artifact.versioning.*;

/** Translate SRG member names for local headless tests only. Never package the resulting classes. */
public final class PrepareVettura {
    public static void main(String[] args) throws Exception {
        String id=args[0], version=args[1];
        var names=new HashMap<String,String>();
        try (var lines=Files.lines(Path.of("build/createMcpToSrg/output.tsrg"))) {
            lines.filter(s->s.startsWith("\t") && !s.startsWith("\t\t")).forEach(s->{
                String[] parts=s.trim().split(" ");
                String key=parts[parts.length-1];
                if(key.startsWith("m_") || key.startsWith("f_")) names.put(key,parts[0]);
            });
        }
        if(!"render".equals(names.get("m_88315_"))) throw new IOException("Unexpected Forge mapping");
        var mapper=new Remapper(){
            public String mapMethodName(String owner,String name,String desc){return names.getOrDefault(name,name);}
            public String mapFieldName(String owner,String name,String desc){return names.getOrDefault(name,name);}
        };
        try(var jar=new JarFile(args[2])){
            String toml=new String(jar.getInputStream(jar.getEntry("META-INF/mods.toml")).readAllBytes(),java.nio.charset.StandardCharsets.UTF_8);
            if(!toml.contains("modId=\""+id+"\"") || !toml.contains("version=\""+version+"\""))
                throw new IOException("Expected "+id+" "+version);
            if(id.equals("vettura")){
                String metadata=Files.readString(Path.of("src/main/resources/META-INF/mods.toml"));
                String range=metadata.split("modId=\"vettura\"")[1].split("versionRange=\"")[1].split("\"")[0];
                var accepted=VersionRange.createFromVersionSpec(range);
                for(String candidate:List.of("1.2.1","1.2.8","1.2.9","1.2.9.1","1.2.10","1.3.0","2.0.0")){
                    boolean ok=accepted.containsVersion(new DefaultArtifactVersion(candidate));
                    System.out.println("Vettura "+candidate+" accepted="+ok);
                    if(ok!=candidate.equals(version))throw new AssertionError(candidate);
                }
            }
            try(var out=new JarOutputStream(new BufferedOutputStream(Files.newOutputStream(Path.of(args[3]))))){
                int count=0;
                for(var e:Collections.list(jar.entries())){
                    if(e.isDirectory() || e.getName().startsWith("META-INF/"))continue;
                    byte[] bytes;
                    try(var in=jar.getInputStream(e)){bytes=in.readAllBytes();}
                    if(e.getName().endsWith(".class")){
                        ClassWriter writer=new ClassWriter(0);
                        new ClassReader(bytes).accept(new ClassRemapper(writer,mapper),0);
                        bytes=writer.toByteArray();
                        count++;
                    }
                    out.putNextEntry(new JarEntry(e.getName()));
                    out.write(bytes);
                    out.closeEntry();
                }
                System.out.println(id+" "+version+" classes="+count);
            }
        }
    }
}
