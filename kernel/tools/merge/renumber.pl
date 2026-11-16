#!/usr/bin/perl
# Renumbers placeholder decisions (numbers >= 5000, written by unit branches) to continue after the highest real
# number, in file order: docs/decisions.md, then the fragments in docs/decisions.d/ by name (decision 2479). Rewrites
# "decision N" / "decisions N" references to them in the kernel's, the modelling layer's and the sketching package's
# docs, sources, tests and change fragments, and the READMEs. Usage: perl renumber.pl <kernel root> [floor]
use strict;
use warnings;
use File::Find;

my $root = shift or die "usage: renumber.pl <repo> [floor]\n";
# Placeholders are numbered after the larger of this branch's highest number and the floor, so a branch can number
# past another branch's decisions
my $floor = shift // 0;
my $file = "$root/docs/decisions.md";
my @decisionFiles = ($file, sort glob("$root/docs/decisions.d/*.md"));

my $max = 0;
my %map;
my @headings;
for my $f (@decisionFiles) {
    open my $in, '<', $f or next;
    while (<$in>) {
        next unless /^(\d+)\. /;
        if ($1 < 5000) { $max = $1 if $1 > $max; } else { push @headings, $1; }
    }
    close $in;
}
$max = $floor if $floor > $max;
my $next = $max + 1;
for (@headings) { $map{$_} = $next++ unless exists $map{$_}; }

# Earlier renumberings, latest last: a reference to a placeholder that has no heading in this merge (a unit citing
# one renumbered before it merged) takes its most recent mapping. Placeholders are reused across units, so a
# heading in this merge always wins. The history is decision-map.txt and then decision-map.d/*.txt, each fragment
# named after the first number it gave, so branches never append to one file
(my $dir = __FILE__) =~ s/[^\/\\]+$//;
my %hist;
for my $h ("${dir}decision-map.txt", sort { ($a =~ /(\d+)\.txt$/)[0] <=> ($b =~ /(\d+)\.txt$/)[0] } glob("${dir}decision-map.d/*.txt")) {
    open my $hh, '<', $h or next;
    while (<$hh>) { $hist{$1} = $2 if /^(\d+) (\d+)\r?$/; }
    close $hh;
}
my %new = %map;
for my $k (keys %hist) { $map{$k} = $hist{$k} unless exists $map{$k}; }
if (%new) {
    my @given = sort { $a <=> $b } values %new;
    mkdir "${dir}decision-map.d";
    open my $ha, '>', "${dir}decision-map.d/$given[0].txt" or die $!;
    print $ha "$_ $new{$_}\n" for sort { $a <=> $b } keys %new;
    close $ha;
}
exit 0 unless %map;

# Every number in a reference list: "decision N", "decisions N, M and P–Q"
my $refs = sub {
    my ($t) = @_;
    $t =~ s{\b([Dd]ecisions?\s+\d+(?:\s*(?:,|and|–|-|to)\s*\d+)*)}{
        my $l = $1; $l =~ s/(\d+)/exists $map{$1} ? $map{$1} : $1/ge; $l
    }ge;
    return $t;
};

my $rewrite = sub {
    my ($text) = @_;
    $text =~ s/^(\d+)\. /exists $map{$1} ? "$map{$1}. " : "$1. "/gme;
    return $refs->($text);
};

my %isDecisions = map { $_ => 1 } @decisionFiles;
my @files;
my @dirs = (map({ "$root/$_" } qw(docs src tests tools samples benchmarks changelog.d)),
            map({ "$root/../modeling/$_" } qw(docs src tests changelog.d)),
            map({ "$root/../sketching/$_" } qw(docs src tests changelog.d)));
find(sub { push @files, $File::Find::name if -f && /\.(md|cs|csproj|props|targets|ps1|py|cpp|sh|sed)$/ && $File::Find::name !~ m{/(bin|obj|node_modules)/} },
     grep { -d } @dirs);
# The READMEs, and the files at each package's top level (Directory.Build.props, notices)
push @files, grep { -f } "$root/../README.md";
for my $package (qw(kernel modeling sketching)) {
    push @files, grep { -f && /\.(md|props|targets)$/ } glob("$root/../$package/*");
}
for my $f (@files) {
    local $/;
    open my $h, '<', $f or next;
    my $old = <$h>;
    close $h;
    my $new = $isDecisions{$f} ? $rewrite->($old) : $refs->($old);
    if ($new ne $old) { open my $o, '>', $f or die $!; print $o $new; close $o; }
}
print join(", ", map { "$_->$new{$_}" } sort { $a <=> $b } keys %new), "\n";
