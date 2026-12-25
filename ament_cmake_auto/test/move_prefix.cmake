# Move an installation so that nothing can use its original location.
file(REMOVE_RECURSE "${destination}")
file(RENAME "${source}" "${destination}")
