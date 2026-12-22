# Parse the installed NVIDIA BSP's mode declarations and the read-only query.
# An unreadable or unrecognised configuration cannot prove a mode absent.
BEGIN {
    n = split(active, rows, "\n")
    for (i = 1; i <= n; i++) {
        line = toupper(rows[i])
        if (line ~ /NV POWER MODE[[:space:]]*:/) {
            sub(/^.*NV POWER MODE[[:space:]]*:[[:space:]]*/, "", line)
            active_name = line
            if (rows[i+1] ~ /^[[:space:]]*[0-9]+[[:space:]\r]*$/)
                active_id = int(rows[i+1])
        }
    }
}
toupper($0) ~ /^[[:space:]]*<[[:space:]]*POWER_MODEL[[:space:]]/ {
    print $0
    line = toupper($0)
    if (match(line, /ID[[:space:]]*=[[:space:]]*[0-9]+/)) {
        id = substr(line, RSTART, RLENGTH)
        sub(/^[^0-9]+/, "", id)
        if (line ~ /NAME[[:space:]]*=/) {
            sub(/^.*NAME[[:space:]]*=[[:space:]]*/, "", line)
            sub(/[>].*$/, "", line)
            names[int(id)] = line
            definitions++
            if (line ~ /MAXN[ _-]+SUPER/) super_ids = super_ids (super_ids ? "," : "") id
        }
    }
}
END {
    is_active = active_name ? (active_name ~ /MAXN[ _-]+SUPER/ ? "yes" : "no") : "unknown"
    source = super_ids != "" || is_active == "yes" ? "present" : (definitions ? "absent" : "unknown")
    discovered = super_ids != "" ? super_ids : (is_active == "yes" && active_id != "" ? active_id : "unknown")
    mode2 = (2 in names) ? (names[2] ~ /MAXN[ _-]+SUPER/ ? "yes" : "no") : (definitions ? "no" : "unknown")
    if (!(2 in names) && active_id != "" && active_id == 2) mode2 = is_active
    printf("MAXN SUPER: %s; ID=%s; active=%s; ID 2 is MAXN SUPER=%s\n", source, discovered, is_active, mode2)
}
