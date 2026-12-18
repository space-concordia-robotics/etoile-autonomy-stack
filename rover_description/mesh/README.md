# Mesh levels

HIGH contains byte-for-byte original STL copies, preserving import subdirectories.
LOW is reserved for decimation and starts empty. geometry:=low reports unavailable.
geometry:=high (or cad) uses HIGH for visuals and collisions; geometry:=hybrid
uses HIGH visuals with cylinder collisions; cylinders uses no mesh files.
