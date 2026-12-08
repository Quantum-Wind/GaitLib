"""Writes a names-only version of clang-uml's overview diagram.

Reads docs/uml/overview.puml (the full diagram, with members) and writes
docs/uml/overview-abridged.puml and docs/uml/overview-abridged.mmd, which keep
every class and relationship but no members, using the members only to get the
UML right:

- A class whose methods are all pure virtual (apart from its destructor) and
  that has no fields is an <<interface>>, and a subclass realizes it (<|..).
  Any other class clang-uml marks abstract stays {abstract}.
- A field held by value or by std::unique_ptr is composition (*--); one held by
  std::shared_ptr or a raw pointer is association (-->). The edge is labeled
  with the field's name (without m_) and its multiplicity: N for a
  std::array<..., N>, 0..1 for the fields in OPTIONAL, 1 otherwise.
- Namespaces under gaitlib become packages.

It also writes docs/uml/overview-abridged-<view>.{puml,mmd}, one per entry in
VIEWS: the same names-only diagram cut down to the listed classes and the
relationships between them.

Run from the repo root after clang-uml.
"""

import pathlib
import re

UML = pathlib.Path(__file__).resolve().parent
TITLE = "GaitLib overview (abridged)"

# Owned objects that may be absent (a null std::unique_ptr is allowed). Keep in
# step with the constructors: these are the ones they don't require.
OPTIONAL = {
    ("GaitDrive", "gyro"),
    ("GaitModule", "policy"),
    ("GaitModule", "driveVelocityController"),
    ("CVTTransmission", "actuatorController"),
}

# Scoped cuts of the abridged overview: stem -> (title, class names). A view
# keeps the relationships whose both ends it lists, so each lists the
# interfaces its classes extend or hold. Every overview class must be in one.
VIEWS = {
    "drive": ("Overview: drive structure", {
        "GaitDrive", "GaitModule", "ModuleIO", "GyroIO", "Transmission",
        "ShiftPolicy", "DriveVelocityController", "LQIDriveVelocityController",
        "EnergyMeter"}),
    "transmissions": ("Overview: transmissions", {
        "Transmission", "CVTTransmission", "DiscreteTransmission",
        "FixedTransmission", "CVTIO", "DiscreteIO", "CVTActuatorController"}),
    "shift-policies": ("Overview: shift policies", {
        "ShiftPolicy", "PowerBandPolicy", "SpeedThresholdPolicy",
        "RatioSearchPolicy", "MPCPolicy", "NeuralNetworkPolicy", "ManualPolicy"}),
    "hardware-io": ("Overview: hardware IO", {
        "ModuleIO", "GyroIO", "CVTIO", "DiscreteIO", "CVTIOServo",
        "DiscreteIOServo", "ServoActuator", "ModuleIOTalonFX", "GyroIOPigeon2"}),
    "sim-io": ("Overview: simulation IO", {
        "ModuleIO", "CVTIO", "DiscreteIO", "ModuleIOSim", "CVTIOSim",
        "DiscreteIOSim", "SimGearbox"}),
}

DECL = re.compile(r'^(class|abstract|enum|interface) "([^"]+)" as (C_\d+)$')
BODY = re.compile(r"^(class|abstract|enum|interface) (C_\d+) \{$")
EDGE = re.compile(r"^(C_\d+) (\S+) (C_\d+)(?: : (.*))?$")


def parse(text):
    classes, edges, body = {}, [], None
    for line in text.splitlines():
        if body is not None:
            if line == "}":
                body = None
            elif line not in ("..", "__"):
                classes[body]["members"].append(line)
        elif m := DECL.match(line):
            kind, name, cid = m.groups()
            classes[cid] = {"kind": kind, "name": name, "members": []}
        elif m := BODY.match(line):
            body = m.group(2)
        elif m := EDGE.match(line):
            edges.append(m.groups())
    return classes, edges


def is_interface(cls):
    if cls["kind"] != "abstract":
        return False
    for member in cls["members"]:
        if "(" not in member:
            return False  # a field
        name = member.removeprefix("{abstract} ").lstrip("+-#")
        if name.startswith("~"):
            continue  # destructor
        if not member.startswith("{abstract}"):
            return False
    return True


def field_type(cls, field):
    for member in cls["members"]:
        if "(" not in member and member.lstrip("+-#").startswith(field + " : "):
            return member.split(" : ", 1)[1]
    raise SystemExit(f"{cls['name']} has no field {field}")


def split_name(qualified):
    package, _, name = qualified.rpartition("::")
    return package, name


def main():
    classes, edges = parse((UML / "overview.puml").read_text())
    names = {cid: split_name(c["name"])[1] for cid, c in classes.items()}
    stereotype = {}
    for cid, cls in classes.items():
        if is_interface(cls):
            stereotype[cid] = "interface"
        elif cls["kind"] == "abstract":
            stereotype[cid] = "abstract"

    relations = []  # (source, arrow, target, near, far, label)
    for source, arrow, target, label in edges:
        if arrow == "<|--":  # target extends source
            kind = "realization" if stereotype.get(source) == "interface" else "generalization"
            relations.append((names[source], kind, names[target], "", "", ""))
            continue
        field = (label or "").lstrip("+-#")
        type_ = field_type(classes[source], field)
        role = field[2:] if field.startswith("m_") else field
        shared = "shared_ptr" in type_ or type_.rstrip().endswith("*")
        if m := re.match(r"std::array<.*,\s*(\d+)>$", type_):
            count = m.group(1)
        elif (names[source], role) in OPTIONAL:
            count = "0..1"
        else:
            count = "1"
        kind = "association" if shared else "composition"
        relations.append((names[source], kind, names[target], "", count, role))

    packages = {}
    for cid, cls in classes.items():
        packages.setdefault(split_name(cls["name"])[0], []).append(cid)

    write(TITLE, "overview-abridged", classes, names, stereotype, packages, relations)

    known = set(names.values())
    covered = set()
    for stem, (title, keep) in VIEWS.items():
        if missing := keep - known:
            raise SystemExit(f"view {stem} lists unknown classes: {sorted(missing)}")
        covered |= keep
        view_packages = {}
        for package, cids in packages.items():
            if kept := [cid for cid in cids if names[cid] in keep]:
                view_packages[package] = kept
        view_stereotype = {cid: s for cid, s in stereotype.items() if names[cid] in keep}
        view_relations = [r for r in relations if r[0] in keep and r[2] in keep]
        write(title, f"overview-abridged-{stem}", classes, names, view_stereotype,
              view_packages, view_relations)
    if uncovered := known - covered:
        raise SystemExit(f"classes in no view (add them to VIEWS): {sorted(uncovered)}")


def write(title, stem, classes, names, stereotype, packages, relations):
    write_plantuml(title, stem, classes, names, stereotype, packages, relations)
    write_mermaid(title, stem, names, stereotype, packages, relations)


PUML_ARROW = {"generalization": "<|--", "realization": "<|..",
              "composition": "*--", "association": "-->"}
MMD_ARROW = PUML_ARROW


def edge_text(source, kind, target, far, label, arrow_map):
    far_text = f' "{far}"' if far else ""
    label_text = f" : {label}" if label else ""
    return f"{source} {arrow_map[kind]}{far_text} {target}{label_text}"


def write_plantuml(title, stem, classes, names, stereotype, packages, relations):
    lines = ["@startuml", f"title {title}", "hide empty members", ""]

    def declare(cid, indent):
        kind = {"interface": "interface", "abstract": "abstract class"}.get(
            stereotype.get(cid), "enum" if classes[cid]["kind"] == "enum" else "class")
        lines.append(f'{indent}{kind} "{names[cid]}" as {names[cid]}')

    for package in sorted(packages):
        if package:
            lines.append(f"package {package} {{")
            for cid in sorted(packages[package], key=names.get):
                declare(cid, "  ")
            lines.append("}")
        else:
            for cid in sorted(packages[package], key=names.get):
                declare(cid, "")
    lines.append("")
    lines += [edge_text(s, k, t, f, l, PUML_ARROW) for s, k, t, _, f, l in relations]
    lines.append("@enduml")
    (UML / f"{stem}.puml").write_text("\n".join(lines) + "\n")


def write_mermaid(title, stem, names, stereotype, packages, relations):
    lines = ["---", f"title: {title}", "---", "classDiagram"]
    for package in sorted(packages):
        members = sorted(packages[package], key=names.get)
        if package:
            lines.append(f"    namespace {package} {{")
            lines += [f"        class {names[cid]}" for cid in members]
            lines.append("    }")
        else:
            lines += [f"    class {names[cid]}" for cid in members]
    for cid, kind in sorted(stereotype.items(), key=lambda item: names[item[0]]):
        lines.append(f"    <<{kind}>> {names[cid]}")
    lines += ["    " + edge_text(s, k, t, f, l, MMD_ARROW) for s, k, t, _, f, l in relations]
    (UML / f"{stem}.mmd").write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
