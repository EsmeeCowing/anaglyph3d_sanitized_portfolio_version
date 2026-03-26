#This is a quick python script that converts .obj files into mesh_ts that can be copied and pasted into the code

name = "model"

vertices = []
edges = set()

with open(f"{name}.obj") as file:
    for line in file:
        if line[:2] == "v ":
            v, x, y, z = line.split()[:4]
            vertices.append((float(x), float(y), float(z)))
        elif line[:2] == "f ":
            vertex_data = line.split()[1:] #1: cuts out f
            face = [int(index.split("/")[0]) - 1 for index in vertex_data] #subtracting 1 to zero-index because objs 1-index. Also, we only want the 0th element because that's the vertex the other stuff is textures/other junk
            for i in range(len(face)):
                a = face[i]
                b = face[(i + 1) % len(face)] #% logic is to wrap around to beginning for final part of face
                edges.add(tuple(sorted((a, b)))) #sorting edges so that set will take out any duplicates
num_vertices = len(vertices)
num_edges = len(edges)

with open(f"{name}.c", "w") as out:
    #vertices
    out.write("vertex_t object_vertices[] = {")
    for v in vertices:
       out.write(f"{{{v[0]}, {v[1]}, {v[2]}}}, ")
    out.write("};\n\n")

    #edges
    out.write("edge_t object_edges[] = {")
    for a, b in edges: 
        out.write(f"{{{a}, {b}, GL_WHITE}},")
    out.write("};\n\n")


    #creating actual model
    out.write("mesh_t object;\n")
    out.write("object.vertices = object_vertices;\n")
    out.write("object.edges = object_edges;\n")
    out.write(f"object.num_vertices = {num_vertices};\n")
    out.write(f"object.num_edges = {num_edges};\n")