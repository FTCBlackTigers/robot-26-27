package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.junit.Test;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;

/**
 * Two OpModes with the same name make the Robot Controller app refuse to load (see commit 7b6a790,
 * duplicate "AutoPath"). This scans the TeamCode sources so it runs on a laptop, no robot needed.
 */
public class OpModeNamesTest {
    private static final Pattern ANNOTATION = Pattern.compile(
            "^\\s*@(Autonomous|TeleOp)\\s*\\(([^)]*)\\)", Pattern.MULTILINE);
    private static final Pattern NAME = Pattern.compile("name\\s*=\\s*\"([^\"]*)\"");

    @Test
    public void opModeNamesAreUnique() throws IOException {
        Path root = Paths.get("src/main/java"); // Gradle runs unit tests from the TeamCode module dir
        assertTrue("source root not found: " + root.toAbsolutePath(), Files.isDirectory(root));

        Map<String, List<String>> byName = new HashMap<>();
        try (Stream<Path> files = Files.walk(root)) {
            for (Path file : (Iterable<Path>) files.filter(p -> p.toString().endsWith(".java"))::iterator) {
                String src = new String(Files.readAllBytes(file), StandardCharsets.UTF_8);
                if (src.contains("@Disabled")) continue; // disabled OpModes are not registered
                Matcher a = ANNOTATION.matcher(src);
                while (a.find()) {
                    Matcher n = NAME.matcher(a.group(2));
                    // No name = the RC uses the class name, which is unique per package anyway.
                    String name = n.find() ? n.group(1) : file.getFileName().toString().replace(".java", "");
                    byName.computeIfAbsent(name, k -> new ArrayList<>()).add(root.relativize(file).toString());
                }
            }
        }

        StringBuilder dupes = new StringBuilder();
        byName.forEach((name, where) -> {
            if (where.size() > 1) dupes.append("\n  \"").append(name).append("\": ").append(where);
        });
        if (dupes.length() > 0) fail("Duplicate OpMode names:" + dupes);
        assertTrue("found no OpModes, scan is broken", byName.size() > 0);
    }
}
